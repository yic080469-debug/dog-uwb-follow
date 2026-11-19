import ast
import json
import math
import socket
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest

from m20_follow.follow_mode import FollowMode
from m20_follow.auto_follow import AutoFollow
from m20_follow.straight_test import StraightTest
from m20_follow.transport import M20Session, Decoder, MODE, update_state
from test_native import ready, settings, basic


def test_selection_defaults_persists_and_rejects_invalid(tmp_path):
    path = tmp_path/'follow_mode.json'
    mode = FollowMode(path)
    assert mode.value == 2
    mode.save('normal')
    assert FollowMode(path).value == 0
    mode.save('assist')
    assert FollowMode(path).value == 2
    with pytest.raises(ValueError): mode.save('navigation')
    assert mode.value == 2
    path.write_text('{"mode":"bad"}')
    with pytest.raises(ValueError): FollowMode(path)


def test_failed_persistence_does_not_change_selection(tmp_path):
    mode = FollowMode(tmp_path/'mode.json')
    with patch('m20_follow.follow_mode.os.replace', side_effect=OSError):
        with pytest.raises(OSError): mode.save('normal')
    assert mode.value == 2 and not mode.path.exists()


@pytest.mark.parametrize('ooa', [None, 0, 1, 2, 3, 9])
def test_normal_mode_does_not_require_obstacle_status(ooa):
    state = replace(ready(), mode=0, ooa=ooa)
    assert state.ready(100., native=True, follow_mode=0)
    assert state.assist_blocker(100., True, follow_mode=0) is None
    f = StraightTest(5435, 5435); f.follow_mode = 0
    assert f.blockers(100., state, None, True) == ['test_confirmation_required']
    s = M20Session('unused', 1, settings=settings(straight_test_enabled=True))
    s.follow_mode, s._state = 0, state
    assert s.confirm_test_control(100.) and s.start_test_control(100., None)
    s.set_test_axis(.1, 100., state.fault_epoch, None, yaw=.6)
    assert s.permitted_test_axes(100.01) == (.1, .6)
    msg = basic(mode=0, ooa=ooa)
    updated = update_state(state, msg, 100.02, native=True, follow_mode=0)
    assert updated.fault_epoch == state.fault_epoch
    assert update_state(state, basic(mode=2), 100.02, native=True,
                        follow_mode=0).fault_epoch > state.fault_epoch


@pytest.mark.parametrize('mode', [0, 2])
@pytest.mark.parametrize('fault', ['emergency', 'stale', 'mode', 'charge', 'sleep', 'motion', 'gait'])
def test_both_modes_keep_chassis_guards(mode, fault):
    state = replace(ready(), mode=mode)
    changes = {'emergency': {'hes': 1}, 'stale': {'basic_at': 98.},
               'mode': {'mode': 1}, 'charge': {'charge': 1}, 'sleep': {'sleep': 1},
               'motion': {'motion': 0}, 'gait': {'gait': 0x3002}}[fault]
    assert not replace(state, **changes).ready(100., native=True, follow_mode=mode)


@pytest.mark.parametrize('target', [0, 2])
def test_mode_command_waits_for_stationarity_and_new_feedback(target):
    s = M20Session('unused', 1, settings=settings(straight_test_enabled=True))
    s.follow_mode = target
    s._state = replace(ready(), mode=2-target, ooa=0, stationary_since=None)
    assert not s.request_assist(100., require_stationary=True)[0]
    s._state = replace(s._state, stationary_since=99.)
    assert s.request_assist(100., require_stationary=True)[0]
    client, server = socket.socketpair()
    try:
        s._mode_tick(client, 100.05)
        frames = Decoder().feed(server.recv(65536))
        assert [(f['Type'], f['Command'], f['Items']) for f in frames] == [(*MODE, {'Mode': target})]
        assert s.assist_status() == 'awaiting_feedback'
        s._state = replace(s._state, mode=target, ooa=2)
        s._mode_tick(client, 100.1)
        assert s.assist_status() == 'awaiting_feedback'  # old feedback is insufficient
        s._state = replace(s._state, basic_at=100.2, motion_at=100.2)
        s._mode_tick(client, 100.21)
        assert s.assist_status() == ('normal_mode_ready' if target == 0 else 'native_avoidance_ready')
    finally:
        client.close(); server.close()


def test_selection_atomically_revokes_old_sender_commands():
    s = M20Session('unused', 1, settings=settings(straight_test_enabled=True))
    s._state = ready()
    s.confirm_test_control(100.); s.start_test_control(100., None)
    s.set_test_axis(.6, 100., 5, None, yaw=.6)
    assert s.permitted_test_axes(100.01) == (.6, .6)
    s.select_follow_mode(0, 100.02)
    assert s.permitted_test_axes(100.03) == (0., 0.)
    assert not s.test_confirmed(100.03) and s.follow_mode == 0


def callback_class():
    # Execute the real callbacks without importing ROS on the Windows test host.
    path = Path(__file__).parents[1]/'m20_follow/ros_node.py'
    tree = ast.parse(path.read_text(encoding='utf-8'))
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'FollowerNode')
    names = {'select_follow_mode', 'select_assist_mode', 'select_normal_mode', 'select_stairs_mode', 'automatic_tick',
             'set_auto_stand', 'enable_auto_stand', 'disable_auto_stand'}
    cls.bases, cls.decorator_list = [], []
    cls.body = [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in names]
    scope = {'time': SimpleNamespace(monotonic=lambda: 100.), 'SimpleNamespace': SimpleNamespace,
             'math': math}
    exec(compile(ast.fix_missing_locations(ast.Module(body=[cls], type_ignores=[])), str(path), 'exec'), scope)
    return scope['FollowerNode']


@pytest.mark.parametrize('inhibited', [False, True])
def test_controller_switch_stops_saves_and_preserves_explicit_stop(tmp_path, inhibited):
    node = callback_class()()
    node.follow_mode = FollowMode(tmp_path/'mode.json')
    node.auto = AutoFollow({'enabled': True, 'exclusive_control': True}, tmp_path/'stop.json')
    if inhibited: node.auto.inhibit('emergency_stop')
    node.straight = Mock(); node.session = Mock(); node.test_log = Mock()
    node.auto_owned_mode = True
    node.test_allowed = lambda: True
    response = node.select_normal_mode(None, SimpleNamespace())
    assert response.success and FollowMode(node.follow_mode.path).value == 0
    node.straight.stop.assert_called_once_with('follow_mode_changing')
    node.session.stop_test.assert_called_once()
    node.session.select_follow_mode.assert_called_once_with(0, 100., follow_gait=0x1001)
    node.session.request_assist.assert_not_called()
    assert node.auto.inhibited == inhibited
    if inhibited: assert node.auto.reason == 'emergency_stop'
    assert node.auto.follow_mode == node.straight.follow_mode == 0


def test_automatic_mode_negotiation_uses_saved_normal_mode(tmp_path):
    node = callback_class()()
    node.follow_mode = FollowMode(tmp_path/'mode.json'); node.follow_mode.save('normal')
    node.auto = AutoFollow({'enabled': True, 'exclusive_control': True}, tmp_path/'stop.json')
    node.auto.follow_mode = 0
    node.auto_owned_mode = False
    node.straight = StraightTest(5435, 5435); node.straight.follow_mode = 0
    node.test_target_reason = None
    node.session = M20Session('unused', 1, settings=settings(straight_test_enabled=True))
    node.session.follow_mode = 0
    node.test_allowed = lambda: True
    node.start_follow = Mock(return_value=SimpleNamespace(success=True))
    for i in range(13):
        now = 100.+i*.1
        state = replace(ready(now), mode=2, stationary_since=99.)
        node.session._state = state
        node.straight.bearing_deg = 20.
        node.straight.direction_context = {'phase': 'front', 'pair_at': now,
            'A_distance_m': 2.9, 'B_distance_m': 2.5,
            'B_azimuth_deg': 20., 'B_elevation_deg': 0.}
        node.automatic_tick(now, state)
    assert node.session.assist_status() == 'queued'
    node.start_follow.assert_not_called()
    now = 101.3
    state = replace(ready(now), mode=0, ooa=None)
    node.straight.direction_context['pair_at'] = now
    node.session.assist_result = 'normal_mode_ready'
    node.automatic_tick(now, state)
    node.start_follow.assert_called_once()
