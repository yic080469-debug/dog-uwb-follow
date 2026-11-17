"""Isolated ROS domain, loopback HTTP and fake Trigger services; no hardware."""
import http.client
import json
import re
import socket
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger


class WebRosTest(unittest.TestCase):
    def test_live_status_and_trigger_bridge(self):
        rclpy.init()
        node = Node("web_fixture", namespace="uwb_follow")
        pub = node.create_publisher(String, "status", 1)
        calls = []
        def command(name, request, response):
            calls.append(name)
            response.success = name in ("disarm", "enable_native_avoidance")
            response.message = ("native_mode_requested" if name == "enable_native_avoidance" else
                                "operator_disarmed" if response.success else "fixture_gate_rejected")
            return response
        node.create_service(Trigger, "arm", lambda q, r: command("arm", q, r))
        node.create_service(Trigger, "disarm", lambda q, r: command("disarm", q, r))
        node.create_service(Trigger, "enable_native_avoidance", lambda q, r: command("enable_native_avoidance", q, r))
        enabled = [False]
        publish = [True]
        def tick():
            if publish[0]:
                pub.publish(String(data=json.dumps({"enabled": enabled[0], "monotonic": time.monotonic(),
                    "avoidance_backend": "native_assist", "native": {"enable_blocker": None},
                    "telemetry": {"anchors": {"A": {"distance_m": 2.5}}}})))
        node.create_timer(.1, tick)
        worker = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
        worker.start()
        with socket.socket() as sock:
            sock.bind(("127.0.0.1", 0))
            port = sock.getsockname()[1]
        def request(method, path, token=None):
            conn = http.client.HTTPConnection("127.0.0.1", port, timeout=4)
            conn.request(method, path, headers={"X-UWB-CSRF": token} if token else {})
            response = conn.getresponse()
            result = response.status, response.read()
            conn.close()
            return result
        with tempfile.TemporaryDirectory() as temp:
            ports = Path(temp)/"ports.json"
            ports.write_text(json.dumps({"uwb_follow_web": port}))
            proc = subprocess.Popen([sys.executable, "-m", "m20_follow.web", "--ports", str(ports),
                                     "--bind", "127.0.0.1"])
            try:
                deadline = time.monotonic()+15
                while True:
                    try:
                        if request("GET", "/healthz")[0] == 200:
                            break
                    except OSError:
                        pass
                    self.assertIsNone(proc.poll())
                    self.assertLess(time.monotonic(), deadline)
                    time.sleep(.1)
                token = re.search("const token='([^']+)'", request("GET", "/")[1].decode()).group(1)
                status = json.loads(request("GET", "/api/status")[1])
                self.assertEqual(status["status"]["telemetry"]["anchors"]["A"]["distance_m"], 2.5)
                self.assertEqual(request("POST", "/api/arm", token)[0], 409)
                self.assertEqual(calls, [])
                enabled[0] = True
                time.sleep(.3)
                code, body = request("POST", "/api/arm", token)
                self.assertEqual(code, 409)
                self.assertEqual(json.loads(body)["message"], "fixture_gate_rejected")
                self.assertEqual(calls, ["arm"])
                self.assertEqual(request("POST", "/api/disarm", token)[0], 200)
                self.assertEqual(request("POST", "/api/native/enable", token)[0], 200)
                publish[0] = False
                time.sleep(3)
                self.assertEqual(request("GET", "/healthz")[0], 503)
                self.assertEqual(request("POST", "/api/arm", token)[0], 409)
                self.assertEqual(request("POST", "/api/disarm", token)[0], 200)
                self.assertEqual(calls, ["arm", "disarm", "enable_native_avoidance", "disarm"])
                print("WEB_ROS_OK telemetry disabled_arm gate_rejection disarm native_enable stale_health")
            finally:
                proc.terminate()
                proc.wait(6)
                rclpy.shutdown()
                worker.join(3)
                node.destroy_node()


if __name__ == "__main__":
    unittest.main()
