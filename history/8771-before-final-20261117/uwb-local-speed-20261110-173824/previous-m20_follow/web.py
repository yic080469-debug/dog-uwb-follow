"""Standalone LAN console: ROS status subscription and arm/disarm clients.

No serial access, chassis connection, shell commands or configuration writes.
FollowerNode remains authoritative for every arm request.
"""
import argparse
import copy
import hmac
import json
import secrets
import signal
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit
from .test_log import default_directory, list_logs, read_log


class StatusCache:
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.lock = threading.Lock()
        self.report = None
        self.received = None

    def update(self, report):
        if isinstance(report, dict):
            with self.lock:
                self.report = copy.deepcopy(report)
                self.received = self.clock()

    def snapshot(self):
        with self.lock:
            age = None if self.received is None else max(0, self.clock() - self.received)
            produced = (self.report or {}).get("monotonic")
            producer_age = None if type(produced) not in (float, int) else self.clock() - produced
            fresh = (age is not None and age <= 2.5 and producer_age is not None
                     and 0 <= producer_age <= 2.5)
            return {"service": "uwb-follow-v2", "fresh": fresh,
                    "status_age_s": age, "producer_age_s": producer_age,
                    "status": copy.deepcopy(self.report)}


def make_handler(bridge):
    token = secrets.token_urlsafe(32)
    page_session = secrets.token_urlsafe(16)
    lease = None
    stop_generation = 0
    lease_lock = threading.Lock()
    page = Path(__file__).with_name("web.html").read_text(encoding="utf-8")
    page = page.replace("__CSRF_TOKEN__", token).replace("__PAGE_SESSION__", page_session).encode("utf-8")

    class Handler(BaseHTTPRequestHandler):
        def setup(self):
            super().setup()
            self.connection.settimeout(4)

        def log_message(self, fmt, *args):
            pass

        def respond(self, code, value, content_type="application/json; charset=utf-8"):
            body = value if isinstance(value, bytes) else json.dumps(value, allow_nan=False).encode()
            self.send_response(code)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("X-Frame-Options", "DENY")
            self.send_header("Content-Security-Policy", "default-src 'self'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; frame-ancestors 'none'")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/":
                return self.respond(200, page, "text/html; charset=utf-8")
            if self.path in ("/api/status", "/healthz"):
                state = {**bridge.cache.snapshot(), "page_session": page_session}
                return self.respond(503 if self.path == "/healthz" and not state["fresh"] else 200, state)
            if self.path == "/api/test/logs":
                try:
                    return self.respond(200, {"logs": list_logs(default_directory())})
                except OSError:
                    return self.respond(503, {"error": "test_log_unavailable"})
            if self.path.startswith("/api/test/logs/"):
                try:
                    return self.respond(200, read_log(default_directory(), self.path[len("/api/test/logs/"):]),
                                        "application/x-ndjson; charset=utf-8")
                except FileNotFoundError:
                    return self.respond(404, {"error": "log_not_found"})
                except (OSError, ValueError):
                    return self.respond(503, {"error": "test_log_unavailable"})
            self.respond(404, {"error": "not_found"})

        def do_POST(self):
            nonlocal lease, stop_generation
            action = {"/api/arm": "arm", "/api/disarm": "disarm",
                      "/api/native/enable": "enable_native_avoidance",
                      "/api/test/prepare": "prepare_test", "/api/test/start": "start_test",
                      "/api/test/heartbeat": "heartbeat_test"}.get(self.path)
            if action is None:
                return self.respond(404, {"error": "not_found"})
            if not hmac.compare_digest(self.headers.get("X-UWB-CSRF", ""), token):
                return self.respond(403, {"error": "csrf_token_required"})
            origin = self.headers.get("Origin")
            if origin:
                parsed = urlsplit(origin)
                if parsed.scheme != "http" or parsed.netloc != self.headers.get("Host"):
                    return self.respond(403, {"error": "origin_rejected"})
            if self.headers.get("Content-Length", "0") != "0" or self.headers.get("Transfer-Encoding"):
                self.close_connection = True
                return self.respond(400, {"error": "empty_body_required"})
            state = bridge.cache.snapshot()
            if action != "disarm":
                if not state["fresh"]:
                    return self.respond(409, {"success": False, "message": "status_stale"})
            if action == "prepare_test" and self.headers.get("X-UWB-Test-Confirm") != "scene-ready-exclusive-control":
                return self.respond(409, {"success": False, "message": "test_confirmation_required"})
            if action == "heartbeat_test":
                with lease_lock:
                    valid = lease is not None and hmac.compare_digest(self.headers.get("X-UWB-Test-Lease", ""), lease)
                if not valid:
                    return self.respond(403, {"success": False, "message": "test_lease_rejected"})
            if action == "arm":
                if state["status"].get("enabled") is not True:
                    return self.respond(409, {"success": False, "message": "execution_disabled"})
            if action == "enable_native_avoidance":
                status = state["status"]
                if status.get("avoidance_backend") != "native_assist":
                    return self.respond(409, {"success": False, "message": "native_backend_required"})
                reason = status.get("native", {}).get("enable_blocker")
                if reason:
                    return self.respond(409, {"success": False, "message": reason})
            # Stopping is always dispatchable, even while another ROS call waits.
            locked = action != "disarm"
            if locked and not bridge.command_lock.acquire(blocking=False):
                return self.respond(409, {"success": False, "message": "command_pending"})
            try:
                with lease_lock:
                    generation = stop_generation
                if action == "disarm":
                    with lease_lock:
                        lease = None
                        stop_generation += 1
                result = bridge.command(action)
                if action == "start_test" and result["success"]:
                    with lease_lock:
                        if generation == stop_generation:
                            lease = secrets.token_urlsafe(32)
                            result = {**result, "lease": lease}
                        else:
                            result = {"success": False, "message": "operator_disarmed"}
                    if not result["success"]:
                        bridge.command("disarm")
            finally:
                if locked:
                    bridge.command_lock.release()
            self.respond(200 if result["success"] else 409, result)

    return Handler


def main():
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from std_msgs.msg import String
    from std_srvs.srv import Trigger

    parser = argparse.ArgumentParser()
    parser.add_argument("--ports", default="/app/default_ports.json")
    parser.add_argument("--bind", default="0.0.0.0")
    args = parser.parse_args()
    port = json.loads(Path(args.ports).read_text(encoding="utf-8"))["uwb_follow_web"]
    if type(port) is not int or not 1 <= port <= 65535:
        raise ValueError("uwb_follow_web must be a valid port in default_ports.json")
    rclpy.init()

    class Bridge(Node):
        def __init__(self):
            super().__init__("web_console", namespace="uwb_follow")
            self.cache = StatusCache()
            self.command_lock = threading.Lock()
            self.trigger_clients = {name: self.create_client(Trigger, name)
                                    for name in ("arm", "disarm", "enable_native_avoidance",
                                                 "prepare_test", "start_test", "heartbeat_test")}
            self.create_subscription(String, "status", self.on_status, 1)

        def on_status(self, msg):
            try:
                self.cache.update(json.loads(msg.data))
            except (ValueError, TypeError):
                self.get_logger().warning("Invalid status JSON")

        def command(self, action):
            client = self.trigger_clients[action]
            if not client.service_is_ready():
                return {"success": False, "message": "ros_service_unavailable"}
            future = client.call_async(Trigger.Request())
            done = threading.Event()
            future.add_done_callback(lambda _: done.set())
            if not done.wait(2):
                future.cancel()
                # Trigger cannot cancel a request already delivered to the server.
                return {"success": False, "message": "response_timeout_check_status"}
            try:
                response = future.result()
                return {"success": response.success, "message": response.message}
            except Exception:
                return {"success": False, "message": "ros_service_error"}

    bridge = Bridge()
    executor = SingleThreadedExecutor()
    executor.add_node(bridge)
    server = ThreadingHTTPServer((args.bind, port), make_handler(bridge))
    server.daemon_threads = True
    worker = threading.Thread(target=executor.spin, daemon=True)
    worker.start()
    server.timeout = .5
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    bridge.get_logger().info(f"UWB console listening on {args.bind}:{port}")
    try:
        while not stop.is_set() and rclpy.ok():
            server.handle_request()
    finally:
        server.server_close()
        executor.shutdown(timeout_sec=3)
        worker.join(3)
        bridge.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
