"""Standalone LAN console: ROS status subscription and arm/disarm clients.

No serial access, chassis connection, shell commands or configuration writes.
FollowerNode remains authoritative for every arm request.
"""
import argparse
import copy
import hmac
import json
import os
import secrets
import signal
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit
from .test_log import default_directory, list_logs, read_log


API_MODE_ACTIONS = {
    "/api/v1/follow/mode/assist": ("assist", "select_assist_mode"),
    "/api/v1/follow/mode/normal": ("normal", "select_normal_mode"),
    "/api/v1/follow/mode/normal_stairs": ("normal_stairs", "select_stairs_mode"),
}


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


def load_api_token():
    """A missing secret disables only the machine API. Never expose the token."""
    path = os.environ.get("UWB_FOLLOW_API_TOKEN_FILE", "")
    if not path:
        return None
    try:
        token = Path(path).read_text(encoding="ascii").strip()
    except FileNotFoundError:
        return None
    if len(token) < 32 or any(ord(c) < 33 or ord(c) > 126 for c in token):
        raise ValueError("UWB API token must contain at least 32 printable ASCII characters")
    return token


def follow_status(snapshot):
    report = snapshot.get("status") or {}
    test = report.get("test") or {}
    fresh = snapshot["fresh"]
    active = test.get("active") is True
    reason = test.get("reason")
    if not fresh:
        state, activity = "unknown", "unknown"
    elif active:
        state = "running"
        rear, side = test.get("rear_turn") or {}, test.get("side_search") or {}
        if rear and rear.get("phase") != "complete":
            activity = "rear_turn"
        elif side and side.get("phase") != "complete":
            activity = "searching"
        elif test.get("target_wait_reason"):
            activity = "waiting_target"
        elif test.get("axis_fraction"):
            activity = "advancing"
        elif test.get("yaw_fraction"):
            activity = "aligning"
        else:
            activity = "holding"
    else:
        state = "stopped" if reason in (None, "test_not_started", "operator_disarmed", "auto_target_lost") else "fault"
        activity = "idle"
    return {"success": fresh, "state": state, "activity": activity,
            "active": active if fresh else None, "fresh": fresh,
            "status_age_s": snapshot["status_age_s"],
            "producer_age_s": snapshot["producer_age_s"],
            "reason": reason if fresh else "status_stale",
            "blockers": test.get("blockers", []),
            "target": {"distance_m": test.get("distance_m"), "bearing_deg": test.get("bearing_deg"),
                       "reason": test.get("target_reason"),
                       "anchors": (report.get("telemetry") or {}).get("anchors", {})},
            "output": {"forward_fraction": test.get("axis_fraction"),
                       "yaw_fraction": test.get("yaw_fraction")},
            "rear_turn": test.get("rear_turn"), "side_search": test.get("side_search"),
            "forward_speed": test.get("forward_speed"), "range_recovery": test.get("range_recovery"),
            "front_rear": test.get("front_rear"),
            "auto_follow": report.get("auto_follow"),
            "follow_mode": report.get("follow_mode"),
            "tracking": report.get("tracking"),
            "robot": {"ready": report.get("robot_ready"), "mode": report.get("mode"),
                      "avoidance_backend": report.get("avoidance_backend"),
                      "native": report.get("native")},
            "local_run": True, "stop_ack_is_physical_confirmation": False}


def make_handler(bridge, api_token=None):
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

        def api_authorized(self):
            if not api_token:
                self.respond(503, {"success": False, "message": "api_not_configured"})
                return False
            expected = ("Bearer " + api_token).encode("ascii")
            supplied = self.headers.get("Authorization", "").encode("utf-8")
            if not hmac.compare_digest(supplied, expected):
                self.respond(401, {"success": False, "message": "unauthorized"})
                return False
            return True

        def api_body(self, start):
            lengths = self.headers.get_all("Content-Length", [])
            if self.headers.get("Transfer-Encoding") or len(lengths) > 1:
                raise ValueError("invalid_body")
            size = int(lengths[0]) if lengths else 0
            if size < 0 or size > 4096:
                raise ValueError("invalid_body")
            if not size:
                if start:
                    raise ValueError("scene_ready_required")
                return
            if self.headers.get_content_type() != "application/json":
                raise ValueError("json_required")
            raw = self.rfile.read(size)
            if len(raw) != size:
                raise ValueError("invalid_body")
            body = json.loads(raw)
            if not isinstance(body, dict) or set(body) - ({"scene_ready"} if start else set()):
                raise ValueError("invalid_body")
            if start and body.get("scene_ready") is not True:
                raise ValueError("scene_ready_required")

        def respond_api_result(self, result, extra_on_success):
            message = result.get("message")
            if message in ("response_timeout_check_status", "ros_service_error"):
                return self.respond(504, {"success": False, "state": "unknown", "message": message,
                                          "status_url": "/api/v1/follow/status"})
            if message == "ros_service_unavailable":
                return self.respond(503, {"success": False, "state": "unknown", "message": message})
            code = 200 if result["success"] else 409
            value = {**result, "status_url": "/api/v1/follow/status"}
            if result["success"]:
                value.update(extra_on_success)
                value["acknowledgement"] = "controller"
            return self.respond(code, value)

        def api_post(self):
            nonlocal lease, stop_generation
            self.close_connection = True
            mode_entry = API_MODE_ACTIONS.get(self.path)
            if self.path not in ("/api/v1/follow/start", "/api/v1/follow/stop") and mode_entry is None:
                return self.respond(404, {"success": False, "message": "not_found"})
            if not self.api_authorized():
                return
            start = self.path.endswith("/start")
            try:
                self.api_body(start)
            except (ValueError, UnicodeError, TimeoutError):
                return self.respond(400, {"success": False, "message": "invalid_request",
                                         "required": {"scene_ready": True} if start else {}})
            if mode_entry is not None:
                mode_name, action = mode_entry
                snapshot = bridge.cache.snapshot()
                if not snapshot["fresh"]:
                    return self.respond(409, {"success": False, "state": "unknown", "message": "status_stale"})
                if not bridge.command_lock.acquire(blocking=False):
                    return self.respond(409, {"success": False, "message": "command_pending"})
                try:
                    previous_mode = ((snapshot.get("status") or {}).get("follow_mode") or {}).get("selected")
                    result = bridge.command(action)
                finally:
                    bridge.command_lock.release()
                return self.respond_api_result(result, {
                    "mode": mode_name,
                    "already_selected": previous_mode == mode_name,
                })
            if start and not bridge.cache.snapshot()["fresh"]:
                return self.respond(409, {"success": False, "state": "unknown", "message": "status_stale"})
            if start and not bridge.command_lock.acquire(blocking=False):
                return self.respond(409, {"success": False, "message": "command_pending"})
            try:
                with lease_lock:
                    generation = stop_generation
                    if not start:
                        lease = None
                        stop_generation += 1
                result = bridge.command("start_follow" if start else "disarm")
                if start:
                    with lease_lock:
                        stopped = generation != stop_generation
                    if stopped:
                        # A stop arriving during a start always wins, even if
                        # its ROS callback ran before the start callback.
                        cleanup = bridge.command("disarm")
                        result = ({"success": False, "message": "operator_disarmed"}
                                  if cleanup["success"] else cleanup)
            finally:
                if start:
                    bridge.command_lock.release()
            return self.respond_api_result(result, {"state": "running" if start else "stopped"})

        def do_GET(self):
            if self.path == "/api/v1/follow/status":
                if not self.api_authorized():
                    return
                value = follow_status(bridge.cache.snapshot())
                return self.respond(200 if value["fresh"] else 503, value)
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
            if self.path.startswith("/api/v1/follow/"):
                return self.api_post()
            action = {"/api/arm": "arm", "/api/disarm": "disarm",
                      "/api/auto/resume": "auto_resume",
                      "/api/auto/stand/on": "enable_auto_stand",
                      "/api/auto/stand/off": "disable_auto_stand",
                      "/api/follow/mode/assist": "select_assist_mode",
                      "/api/follow/mode/normal": "select_normal_mode",
                      "/api/follow/mode/normal_stairs": "select_stairs_mode",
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
                if action in ("start_test", "auto_resume") and result["success"]:
                    with lease_lock:
                        if generation == stop_generation:
                            if action == "start_test":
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
                                                 "prepare_test", "start_test", "start_follow", "heartbeat_test", "auto_resume",
                                                 "select_assist_mode", "select_normal_mode", "select_stairs_mode",
                                                 "enable_auto_stand", "disable_auto_stand")}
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
    server = ThreadingHTTPServer((args.bind, port), make_handler(bridge, load_api_token()))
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
