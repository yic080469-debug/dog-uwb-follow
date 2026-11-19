import json
import time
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
