import http.client
import json
import threading
import time
import unittest
from http.server import ThreadingHTTPServer
from types import SimpleNamespace

from m20_follow.web import StatusCache, make_handler
from test_web import WebTest


class ModeWebTest(WebTest):
    def test_mode_routes_require_fresh_status_and_csrf(self):
        assert self.post('follow/mode/normal')[0] == 409
        self.bridge.cache.update({'monotonic': time.monotonic()})
        assert self.request('POST', '/api/follow/mode/normal')[0] == 403
        assert not self.calls
        assert self.post('follow/mode/normal')[0] == 200
        assert self.calls == ['select_normal_mode']
        assert self.post('follow/mode/assist')[0] == 200
        assert self.calls[-1] == 'select_assist_mode'
        assert self.post('follow/mode/normal_stairs')[0] == 200
        assert self.calls[-1] == 'select_stairs_mode'
        assert self.post('follow/mode/navigation')[0] == 404

    def test_mode_page_contains_saved_selection_controls(self):
        code, page = self.request('GET', '/')
        assert code == 200
        assert b'id="follow-mode-select"' in page
        assert b'value="normal"' in page and b'value="assist"' in page
        assert b'value="normal_stairs"' in page

    def test_mode_route_serializes_controller_calls(self):
        self.bridge.cache.update({'monotonic': time.monotonic()})
        self.bridge.command_lock.acquire()
        try:
            code, data = self.post('follow/mode/normal')
            assert code == 409 and json.loads(data)['message'] == 'command_pending'
            assert not self.calls
        finally:
            self.bridge.command_lock.release()


    def test_auto_stand_routes_require_fresh_csrf_and_serialize(self):
        assert self.post('auto/stand/off')[0] == 409
        self.bridge.cache.update({'monotonic': time.monotonic()})
        assert self.request('POST', '/api/auto/stand/off')[0] == 403
        assert self.post('auto/stand/off', Origin='http://elsewhere.test')[0] == 403
        with self.bridge.command_lock:
            assert self.post('auto/stand/off')[0] == 409
        assert not self.calls
        assert self.post('auto/stand/off')[0] == 200
        assert self.calls == ['disable_auto_stand']
        assert self.post('auto/stand/on')[0] == 200
        assert self.calls[-1] == 'enable_auto_stand'
        assert self.post('auto/stand/unknown')[0] == 404


class ModeMachineApiTest(unittest.TestCase):
    def setUp(self):
        self.calls = []
        self.reply = {'success': True, 'message': 'follow_mode_saved'}

        def command(action):
            self.calls.append(action)
            return dict(self.reply)

        self.bridge = SimpleNamespace(cache=StatusCache(), command_lock=threading.Lock(), command=command)
        self.token = 'a' * 32
        self.server = ThreadingHTTPServer(('127.0.0.1', 0), make_handler(self.bridge, api_token=self.token))
        self.worker = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.worker.start()

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.worker.join(2)

    def api_request(self, path, body=None, headers=None, server=None):
        srv = server or self.server
        client = http.client.HTTPConnection(*srv.server_address, timeout=3)
        client.request('POST', path, body=body, headers=headers or {})
        response = client.getresponse()
        result = response.status, json.loads(response.read())
        client.close()
        return result

    def test_requires_configured_token_and_valid_bearer(self):
        unconfigured = ThreadingHTTPServer(('127.0.0.1', 0), make_handler(self.bridge, api_token=None))
        worker = threading.Thread(target=unconfigured.serve_forever, daemon=True)
        worker.start()
        try:
            code, data = self.api_request('/api/v1/follow/mode/normal', server=unconfigured)
            assert code == 503 and data['message'] == 'api_not_configured'
        finally:
            unconfigured.shutdown()
            unconfigured.server_close()
            worker.join(2)

        code, data = self.api_request('/api/v1/follow/mode/normal')
        assert code == 401 and data['message'] == 'unauthorized'
        code, data = self.api_request('/api/v1/follow/mode/normal', headers={'Authorization': 'Bearer wrong'})
        assert code == 401 and data['message'] == 'unauthorized'
        code, data = self.api_request('/api/v1/follow/mode/navigation',
                                      headers={'Authorization': f'Bearer {self.token}'})
        assert code == 404 and data['message'] == 'not_found'
        assert self.calls == []

    def test_validates_freshness_body_and_lock(self):
        auth = {'Authorization': f'Bearer {self.token}'}
        code, data = self.api_request('/api/v1/follow/mode/normal', headers=auth)
        assert code == 409 and data['message'] == 'status_stale'

        self.bridge.cache.update({'monotonic': time.monotonic(), 'follow_mode': {'selected': 'assist'}})
        code, data = self.api_request('/api/v1/follow/mode/normal', body='{"extra":1}',
                                      headers={**auth, 'Content-Type': 'application/json'})
        assert code == 400 and data['message'] == 'invalid_request'
        code, data = self.api_request('/api/v1/follow/mode/normal', body='not-json',
                                      headers={**auth, 'Content-Type': 'application/json'})
        assert code == 400 and data['message'] == 'invalid_request'

        with self.bridge.command_lock:
            code, data = self.api_request('/api/v1/follow/mode/normal', headers=auth)
            assert code == 409 and data['message'] == 'command_pending'
        assert self.calls == []

    def test_switches_all_three_modes_and_reports_already_selected(self):
        auth = {'Authorization': f'Bearer {self.token}'}
        self.bridge.cache.update({'monotonic': time.monotonic(), 'follow_mode': {'selected': 'assist'}})

        code, data = self.api_request('/api/v1/follow/mode/assist', headers=auth)
        assert code == 200
        assert data == {
            'success': True,
            'message': 'follow_mode_saved',
            'mode': 'assist',
            'already_selected': True,
            'acknowledgement': 'controller',
            'status_url': '/api/v1/follow/status',
        }

        code, data = self.api_request('/api/v1/follow/mode/normal', body='{}',
                                      headers={**auth, 'Content-Type': 'application/json'})
        assert code == 200 and data['mode'] == 'normal' and data['already_selected'] is False

        code, data = self.api_request('/api/v1/follow/mode/normal_stairs', headers=auth)
        assert code == 200 and data['mode'] == 'normal_stairs' and data['already_selected'] is False
        assert self.calls == ['select_assist_mode', 'select_normal_mode', 'select_stairs_mode']

    def test_maps_ros_failures_consistently(self):
        auth = {'Authorization': f'Bearer {self.token}'}
        self.bridge.cache.update({'monotonic': time.monotonic(), 'follow_mode': {'selected': 'assist'}})

        self.reply = {'success': False, 'message': 'ros_service_unavailable'}
        code, data = self.api_request('/api/v1/follow/mode/normal', headers=auth)
        assert code == 503 and data['message'] == 'ros_service_unavailable'

        self.reply = {'success': False, 'message': 'response_timeout_check_status'}
        code, data = self.api_request('/api/v1/follow/mode/normal', headers=auth)
        assert code == 504 and data['message'] == 'response_timeout_check_status'

        self.reply = {'success': False, 'message': 'test_disabled'}
        code, data = self.api_request('/api/v1/follow/mode/normal', headers=auth)
        assert code == 409 and data['success'] is False and data['message'] == 'test_disabled'
