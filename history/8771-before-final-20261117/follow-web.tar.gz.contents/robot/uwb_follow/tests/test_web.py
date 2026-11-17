import http.client
import json
import re
import threading
import time
import unittest
from http.server import ThreadingHTTPServer
from types import SimpleNamespace

from m20_follow.web import StatusCache, make_handler


class WebTest(unittest.TestCase):
    def setUp(self):
        self.calls = []
        def command(action):
            self.calls.append(action)
            return {"success": True, "message": "operator_disarmed"}
        self.bridge = SimpleNamespace(cache=StatusCache(), command_lock=threading.Lock(), command=command)
        self.server = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(self.bridge))
        self.worker = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.worker.start()
        _, page = self.request("GET", "/")
        self.token = re.search("const token='([^']+)'", page.decode()).group(1)

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.worker.join(2)

    def request(self, method, path, **headers):
        client = http.client.HTTPConnection(*self.server.server_address, timeout=3)
        client.request(method, path, headers=headers)
        response = client.getresponse()
        result = response.status, response.read()
        client.close()
        return result

    def post(self, action, **headers):
        return self.request("POST", "/api/"+action, **{"X-UWB-CSRF": self.token, **headers})

    def test_arm_rejects_disabled_and_stale_without_ros_call(self):
        self.assertEqual(self.post("arm")[0], 409)
        self.bridge.cache.update({"enabled": False, "monotonic": time.monotonic()})
        code, body = self.post("arm")
        self.assertEqual(code, 409)
        self.assertEqual(json.loads(body)["message"], "execution_disabled")
        self.bridge.cache.update({"enabled": True, "monotonic": time.monotonic()-10})
        self.assertEqual(self.post("arm")[0], 409)
        self.assertEqual(self.calls, [])

    def test_disarm_available_without_status(self):
        self.assertEqual(self.post("disarm")[0], 200)
        self.assertEqual(self.calls, ["disarm"])

    def test_fresh_arm_delegates_to_ros(self):
        self.bridge.cache.update({"enabled": True, "monotonic": time.monotonic()})
        self.assertEqual(self.post("arm")[0], 200)
        self.assertEqual(self.calls, ["arm"])

    def test_browser_write_protection(self):
        self.assertEqual(self.request("POST", "/api/disarm")[0], 403)
        self.assertEqual(self.post("disarm", Origin="http://elsewhere.test")[0], 403)
        self.assertEqual(self.post("disarm", **{"Content-Length": "10"})[0], 400)
        self.assertEqual(self.calls, [])

    def test_health_tracks_follower_and_get_never_controls(self):
        self.assertEqual(self.request("GET", "/healthz")[0], 503)
        self.bridge.cache.update({"monotonic": time.monotonic(), "enabled": False})
        code, body = self.request("GET", "/healthz")
        self.assertEqual(code, 200)
        self.assertTrue(json.loads(body)["fresh"])
        self.assertEqual(self.request("GET", "/api/arm")[0], 404)
        self.assertEqual(self.calls, [])

    def test_simultaneous_commands_are_rejected(self):
        with self.bridge.command_lock:
            self.assertEqual(self.post("disarm")[0], 409)
        self.assertEqual(self.calls, [])

    def test_native_enable_has_separate_preflight_and_no_execution_toggle(self):
        self.assertEqual(self.post("native/enable")[0], 409)
        self.bridge.cache.update({"enabled": False, "monotonic": time.monotonic(),
            "avoidance_backend": "native_assist", "native": {"enable_blocker": "exclusive_control_unconfirmed"}})
        self.assertEqual(self.post("native/enable")[0], 409)
        self.assertEqual(self.calls, [])
        self.bridge.cache.update({"enabled": False, "monotonic": time.monotonic(),
            "avoidance_backend": "native_assist", "native": {"enable_blocker": None}})
        self.assertEqual(self.post("native/enable")[0], 200)
        self.assertEqual(self.calls, ["enable_native_avoidance"])
        self.assertFalse(self.bridge.cache.snapshot()["status"]["enabled"])


class CacheTest(unittest.TestCase):
    def test_stale_replay_and_isolation(self):
        clock = [100.0]
        cache = StatusCache(lambda: clock[0])
        report = {"monotonic": 100.0, "telemetry": {"anchors": {"A": {"distance_m": 2}}}}
        cache.update(report)
        report["telemetry"]["anchors"]["A"]["distance_m"] = 99
        self.assertEqual(cache.snapshot()["status"]["telemetry"]["anchors"]["A"]["distance_m"], 2)
        self.assertTrue(cache.snapshot()["fresh"])
        clock[0] += 3
        cache.update({"monotonic": 100.0})
        self.assertFalse(cache.snapshot()["fresh"])
        cache.update({"monotonic": 104.0})
        self.assertFalse(cache.snapshot()["fresh"])
