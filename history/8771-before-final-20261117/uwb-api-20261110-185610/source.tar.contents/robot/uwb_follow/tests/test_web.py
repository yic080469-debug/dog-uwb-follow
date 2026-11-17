import http.client
import json
import re
import threading
import time
import unittest
import os
import tempfile
from http.server import ThreadingHTTPServer
from types import SimpleNamespace
from unittest.mock import patch

from m20_follow.web import StatusCache, make_handler, follow_status, load_api_token
from m20_follow.test_log import TestLog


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

    def test_page_session_matches_status_and_changes_with_handler(self):
        _, page = self.request("GET", "/")
        session = re.search("pageSession='([^']+)'", page.decode()).group(1)
        _, body = self.request("GET", "/api/status")
        self.assertEqual(json.loads(body)["page_session"], session)
        self.server.RequestHandlerClass = make_handler(self.bridge)
        _, body = self.request("GET", "/api/status")
        self.assertNotEqual(json.loads(body)["page_session"], session)
        self.assertEqual(self.post("test/prepare")[0], 403)
        self.assertEqual(self.calls, [])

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

    def test_stop_remains_dispatchable_during_pending_commands(self):
        with self.bridge.command_lock:
            self.assertEqual(self.post("disarm")[0], 200)
            self.bridge.cache.update({"enabled": True, "monotonic": time.monotonic()})
            self.assertEqual(self.post("arm")[0], 409)
        self.assertEqual(self.calls, ["disarm"])

    def test_test_confirmation_and_browser_lease(self):
        self.bridge.cache.update({"enabled": False, "monotonic": time.monotonic()})
        self.assertEqual(self.post("test/prepare")[0], 409)
        self.assertEqual(self.calls, [])
        self.assertEqual(self.post("test/prepare", **{"X-UWB-Test-Confirm": "scene-ready-exclusive-control"})[0], 200)
        self.assertEqual(self.post("test/heartbeat")[0], 403)
        code, body = self.post("test/start")
        self.assertEqual(code, 200)
        lease = json.loads(body)["lease"]
        self.assertEqual(self.post("test/heartbeat", **{"X-UWB-Test-Lease": lease})[0], 200)
        self.assertEqual(self.post("disarm")[0], 200)
        self.assertEqual(self.post("test/heartbeat", **{"X-UWB-Test-Lease": lease})[0], 403)
        self.assertEqual(self.calls, ["prepare_test", "start_test", "heartbeat_test", "disarm"])

    def test_stop_during_start_does_not_issue_a_heartbeat_lease(self):
        entered, release = threading.Event(), threading.Event()
        def command(action):
            self.calls.append(action)
            if action == "start_test":
                entered.set()
                release.wait(2)
            return {"success": True, "message": action}
        self.bridge.command = command
        self.bridge.cache.update({"enabled": False, "monotonic": time.monotonic()})
        result = []
        worker = threading.Thread(target=lambda: result.append(self.post("test/start")))
        worker.start()
        self.assertTrue(entered.wait(1))
        self.assertEqual(self.post("disarm")[0], 200)
        release.set()
        worker.join(2)
        self.assertEqual(result[0][0], 409)
        self.assertNotIn("lease", json.loads(result[0][1]))
        self.assertEqual(self.calls, ["start_test", "disarm", "disarm"])

    def test_log_list_and_download_do_not_control_robot(self):
        with tempfile.TemporaryDirectory() as tmp, patch.dict(os.environ, {"UWB_TEST_LOG_DIR": tmp}):
            log = TestLog(tmp)
            self.assertTrue(log.begin({"controller": "fixture"}))
            log.close("operator_disarmed")
            code, body = self.request("GET", "/api/test/logs")
            self.assertEqual(code, 200)
            row = json.loads(body)["logs"][0]
            code, body = self.request("GET", row["download"])
            self.assertEqual(code, 200)
            self.assertEqual(json.loads(body.splitlines()[0])["controller"], "fixture")
            self.assertEqual(self.request("GET", "/api/test/logs/../execution.json")[0], 404)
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


class FollowApiTest(WebTest):
    # Reuse the browser regression cases with the machine API enabled.
    def setUp(self):
        super().setUp()
        self.secret = "fixture-machine-secret-32-characters-long"
        self.server.RequestHandlerClass = make_handler(self.bridge, self.secret)
        _, page = self.request("GET", "/")
        self.token = re.search("const token='([^']+)'", page.decode()).group(1)

    def api(self, action, body=None, auth=True, **headers):
        client = http.client.HTTPConnection(*self.server.server_address, timeout=3)
        method = "GET" if action == "status" else "POST"
        headers = {**({"Authorization": "Bearer " + self.secret} if auth else {}), **headers}
        if body is not None:
            headers["Content-Type"] = "application/json"
        client.request(method, "/api/v1/follow/" + action,
                       body=json.dumps(body) if body is not None else None, headers=headers)
        response = client.getresponse()
        result = response.status, json.loads(response.read())
        client.close()
        return result

    def test_api_requires_independent_secret_and_never_embeds_it(self):
        for action in ("status", "start", "stop"):
            self.assertEqual(self.api(action, auth=False)[0], 401)
            self.assertEqual(self.api(action, auth=False, **{"X-UWB-CSRF": self.token})[0], 401)
        self.assertEqual(self.calls, [])
        self.assertNotIn(self.secret.encode(), self.request("GET", "/")[1])
        self.server.RequestHandlerClass = make_handler(self.bridge)
        self.assertEqual(self.api("stop")[0], 503)

    def test_api_body_and_start_dispatch(self):
        self.bridge.cache.update({"monotonic": time.monotonic()})
        for body in (None, {}, [], {"scene_ready": False}, {"scene_ready": 1},
                     {"scene_ready": True, "speed": 1}):
            self.assertEqual(self.api("start", body)[0], 400)
        self.assertEqual(self.calls, [])
        code, value = self.api("start", {"scene_ready": True})
        self.assertEqual(code, 200)
        self.assertEqual(value["state"], "running")
        self.assertEqual(self.calls, ["start_follow"])
        self.assertEqual(self.api("stop")[0], 200)
        self.assertEqual(self.api("stop", {})[0], 200)
        self.assertEqual(self.calls[-2:], ["disarm", "disarm"])

    def test_api_stale_stop_and_shared_browser_lock(self):
        self.bridge.cache = StatusCache()
        self.assertEqual(self.api("status")[0], 503)
        self.assertEqual(self.api("start", {"scene_ready": True})[0], 409)
        with self.bridge.command_lock:
            self.assertEqual(self.api("stop")[0], 200)
            self.bridge.cache.update({"monotonic": time.monotonic()})
            self.assertEqual(self.api("start", {"scene_ready": True})[0], 409)
        self.assertEqual(self.calls, ["disarm"])

    def test_api_timeout_is_unknown_and_never_retried(self):
        self.bridge.cache.update({"monotonic": time.monotonic()})
        self.bridge.command = lambda action: {"success": False, "message": "response_timeout_check_status"}
        for action in ("start", "stop"):
            code, value = self.api(action, {"scene_ready": True} if action == "start" else None)
            self.assertEqual(code, 504)
            self.assertEqual(value["state"], "unknown")

    def test_api_stop_wins_during_start_including_browser_stop(self):
        for browser in (False, True):
            self.calls.clear()
            entered, release = threading.Event(), threading.Event()
            def command(action):
                self.calls.append(action)
                if action == "start_follow":
                    entered.set()
                    release.wait(2)
                return {"success": True, "message": action}
            self.bridge.command = command
            self.bridge.cache.update({"monotonic": time.monotonic()})
            results = []
            worker = threading.Thread(target=lambda: results.append(self.api("start", {"scene_ready": True})))
            worker.start()
            self.assertTrue(entered.wait(1))
            self.assertEqual((self.post("disarm") if browser else self.api("stop"))[0], 200)
            release.set()
            worker.join(2)
            self.assertEqual(results[0][0], 409)
            self.assertEqual(self.calls, ["start_follow", "disarm", "disarm"])

    def test_api_stop_wins_during_browser_start(self):
        self.bridge.cache.update({"monotonic": time.monotonic()})
        entered, release = threading.Event(), threading.Event()
        def command(action):
            self.calls.append(action)
            if action == "start_test":
                entered.set()
                release.wait(2)
            return {"success": True, "message": action}
        self.bridge.command = command
        results = []
        worker = threading.Thread(target=lambda: results.append(self.post("test/start")))
        worker.start()
        self.assertTrue(entered.wait(1))
        self.assertEqual(self.api("stop")[0], 200)
        release.set()
        worker.join(2)
        self.assertEqual(results[0][0], 409)
        self.assertNotIn("lease", json.loads(results[0][1]))

    def test_api_rejects_chunked_and_oversize(self):
        self.assertEqual(self.api("stop", **{"Content-Length": "5000"})[0], 400)
        self.assertEqual(self.api("stop", **{"Transfer-Encoding": "chunked"})[0], 400)
        self.assertEqual(self.calls, [])


class FollowStatusTest(unittest.TestCase):
    def test_activity_and_stale_status(self):
        cache = StatusCache()
        cases = [({"active": False, "reason": "test_not_started"}, "stopped", "idle"),
                 ({"active": False, "reason": "test_robot_state_lost"}, "fault", "idle"),
                 ({"active": True, "axis_fraction": .6}, "running", "advancing"),
                 ({"active": True, "yaw_fraction": .5}, "running", "aligning"),
                 ({"active": True, "rear_turn": {"phase": "turning"}}, "running", "rear_turn"),
                 ({"active": True, "side_search": {"phase": "searching"}}, "running", "searching"),
                 ({"active": True, "target_wait_reason": "test_tag_unavailable"}, "running", "waiting_target"),
                 ({"active": True}, "running", "holding")]
        for test, state, activity in cases:
            cache.update({"monotonic": time.monotonic(), "test": test})
            value = follow_status(cache.snapshot())
            self.assertEqual((value["state"], value["activity"]), (state, activity))
        cache.update({"monotonic": time.monotonic()-10, "test": {"active": True}})
        value = follow_status(cache.snapshot())
        self.assertEqual(value["state"], "unknown")
        self.assertIsNone(value["active"])

    def test_secret_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "token")
            with patch.dict(os.environ, {"UWB_FOLLOW_API_TOKEN_FILE": path}):
                self.assertIsNone(load_api_token())
                with open(path, "w") as f:
                    f.write("short")
                with self.assertRaises(ValueError):
                    load_api_token()
                with open(path, "w") as f:
                    f.write("x"*40 + "\n")
                self.assertEqual(load_api_token(), "x"*40)
