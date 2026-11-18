"""Staged gait transitions, saved selection and stair motion constraints."""
import math
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from m20_follow.auto_follow import AutoFollow
from m20_follow.follow_mode import FollowMode
from m20_follow.straight_test import StraightTest
from m20_follow.transport import M20Session, MODE, GAIT, update_state
from test_follow_mode import callback_class
from test_native import ready, settings, basic
from test_turn_forward import context


PROFILES = [(2, 0x1001), (0, 0x1001), (0, 0x1003)]


def session(mode=0, gait=0x1003, actual=(0, 0x1001)):
    s = M20Session('unused', 1, settings=settings(straight_test_enabled=True))
    s.select_follow_mode(mode, 99., follow_gait=gait)
    s._state = replace(ready(), mode=actual[0], gait=actual[1], stationary_since=99.)
    s._send = Mock()
    return s


def test_saved_stairs_selection_requires_mode_and_gait_feedback(tmp_path):
    p = tmp_path/'follow_mode.json'
    f = FollowMode(p)
    f.save('normal_stairs')
    f = FollowMode(p)
    assert f.value == 0 and f.gait == 0x1003
    assert not f.status(0, 0x1001)['confirmed']
    assert not f.status(2, 0x1003)['confirmed']
    assert f.status(0, 0x1003)['confirmed']
    assert f.status(0, 0x1003)['obstacle_avoidance'] == 'none'
    f.save('normal')
    assert FollowMode(p).gait == 0x1001


@pytest.mark.parametrize('source', PROFILES)
@pytest.mark.parametrize('target', PROFILES)
def test_transition_waits_for_mode_then_gait_and_fresh_final_feedback(source, target):
    s = session(*target, actual=source)
    assert s.request_assist(100., require_stationary=True)[0]
    if source == target:
        s._mode_tick(None, 100.01)
        s._send.assert_not_called()
        return
    s._mode_tick(None, 100.01)
    if source[0] != target[0]:
        s._send.assert_called_once_with(None, MODE, {'Mode': target[0]})
        # A mode request resets to the base gait, not the requested stair gait.
        s._state = replace(s._state, mode=target[0], gait=0x1001,
                           basic_at=100.05, motion_at=100.05)
        s._mode_tick(None, 100.06)
        if target[1] == 0x1001:
            assert s.assist_status() != 'awaiting_feedback'
            assert s._send.call_count == 1
            return
        s._send.assert_called_with(None, GAIT, {'GaitParam': target[1]})
        assert s._send.call_count == 2
    else:
        s._send.assert_called_once_with(None, GAIT, {'GaitParam': target[1]})
    assert s.assist_status() == 'awaiting_feedback'
    s._state = replace(s._state, gait=target[1])  # old timestamp cannot confirm
    s._mode_tick(None, 100.07)
    assert s.assist_status() == 'awaiting_feedback'
    s._state = replace(s._state, basic_at=100.1, motion_at=100.1)
    s._mode_tick(None, 100.11)
    assert s.assist_status() == ('stairs_mode_ready' if target[1] == 0x1003 else 'normal_mode_ready')


@pytest.mark.parametrize('fault', ['moving', 'emergency', 'unknown_gait', 'stale'])
def test_gait_is_not_sent_while_unsafe_between_transition_stages(fault):
    s = session(actual=(2, 0x1001))
    assert s.request_assist(100., require_stationary=True)[0]
    s._mode_tick(None, 100.01)
    changes = {'moving': {'stationary_since': None, 'vx': .2},
               'emergency': {'hes': 1}, 'unknown_gait': {'gait': 0x1002},
               'stale': {'motion_at': 99.}}[fault]
    s._state = replace(s._state, mode=0, basic_at=100.1, motion_at=100.1, **{
        k: v for k, v in changes.items() if k != 'motion_at'})
    if fault == 'stale': s._state = replace(s._state, motion_at=99.)
    s._mode_tick(None, 100.11)
    assert s._send.call_count == 1
    s._mode_tick(None, 102.1)
    assert s.assist_status() == 'native_mode_feedback_timeout'


def test_stair_transition_requires_stationarity_even_with_test_permission():
    s = session()
    s.confirm_test_control(100.)
    s._state = replace(s._state, stationary_since=None, vx=.1)
    assert s.request_assist(100.) == (False, 'robot_not_stationary')
    s._mode_tick(None, 100.01)
    s._send.assert_not_called()


def test_cancel_between_stages_never_sends_late_gait():
    s = session(actual=(2, 0x1001))
    s.request_assist(100., require_stationary=True)
    s._mode_tick(None, 100.01)
    s.cancel_assist()
    s._state = replace(s._state, mode=0, basic_at=100.1, motion_at=100.1)
    s._mode_tick(None, 100.11)
    assert s._send.call_count == 1 and s.assist_status() == 'cancelled'


def test_late_mode_feedback_does_not_send_an_expired_gait_request():
    s = session(actual=(2, 0x1001))
    s.request_assist(100., require_stationary=True)
    s._mode_tick(None, 100.01)
    s._state = replace(ready(103.), mode=0, stationary_since=99.)
    s._mode_tick(None, 103.01)
    assert s._send.call_count == 1
    assert s.assist_status() == 'native_mode_feedback_timeout'


def test_stair_sender_caps_output_and_wrong_gait_invalidates_epoch():
    s = session(actual=(0, 0x1003))
    s.confirm_test_control(100.)
    assert s.start_test_control(100., None)
    s.set_test_axis(.9, 100., s._state.fault_epoch, None, yaw=.9)
    assert s.permitted_test_axes(100.01) == (.3, .2)
    message = basic(mode=0, ooa=None)
    message['Items']['BasicStatus']['Gait'] = 0x1003
    state = update_state(s._state, message, 100.02, native=True, follow_mode=0, follow_gait=0x1003)
    assert state.fault_epoch == s._state.fault_epoch
    message['Items']['BasicStatus']['Gait'] = 0x1001
    s._state = update_state(state, message, 100.03, native=True, follow_mode=0, follow_gait=0x1003)
    assert s.permitted_test_axes(100.04) == (0., 0.)


def controller():
    f = StraightTest(5435, 5435)
    f.follow_mode, f.follow_gait = 0, 0x1003
    assert f.start(100., replace(ready(), mode=0, gait=0x1003), [])[0]
    return f


def step(f, now, bearing=0., reason=None, changes=None):
    f.direction_context = {**context(now, bearing, 12.), **(changes or {})}
    f.bearing_deg, f.elevation_deg, f.target_sample_at = bearing, 0., now
    f.step(now, replace(ready(now), mode=0, gait=0x1003, yaw=0.), reason, 12., True)
    return f.fraction, f.yaw_fraction


def test_stair_forward_limit_and_recovery_from_target_loss():
    f = controller()
    outputs = [step(f, 100.+i*.05) for i in range(1, 41)]
    assert 0. < max(x for x, _ in outputs) <= .3
    assert f.max_fraction == .3 and f.max_yaw_fraction == .2
    assert step(f, 102.05, reason='test_tag_unavailable') == (0., 0.)
    assert f.active
    outputs = [step(f, 102.05+i*.05) for i in range(1, 41)]
    assert max(x for x, _ in outputs) > 0.


@pytest.mark.parametrize('changes,bearing,reason', [
    ({'phase': 'rear'}, 0., 'test_target_behind'),
    ({'phase': 'unavailable'}, 0., 'test_tag_unavailable'),
    ({'phase': 'ambiguous'}, 0., 'test_front_rear_ambiguous'),
    ({'phase': 'front_single', 'degraded': True}, 0., None),
    ({'pair_at': 99.}, 0., None), ({'A_distance_m': .4}, 0., None),
    ({'B_distance_m': math.inf}, 0., None), ({}, 20.01, None), ({}, -50., None),
])
def test_stairs_never_search_turnaround_or_move_with_bad_front_geometry(changes, bearing, reason):
    f = controller()
    assert step(f, 100.05, bearing, reason, changes) == (0., 0.)
    assert f.active and f.side_search.detail is None and f.rear_turn.detail is None


@pytest.mark.parametrize('inhibited', [False, True])
def test_stairs_callback_stops_saves_pair_and_preserves_stop(tmp_path, inhibited):
    node = callback_class()()
    node.follow_mode = FollowMode(tmp_path/'mode.json')
    node.auto = AutoFollow({'enabled': True, 'exclusive_control': True}, tmp_path/'stop.json')
    if inhibited: node.auto.inhibit('operator_disarmed')
    node.straight, node.session, node.test_log = Mock(), Mock(), Mock()
    node.test_allowed = lambda: True
    response = node.select_stairs_mode(None, SimpleNamespace())
    assert response.success and FollowMode(node.follow_mode.path).gait == 0x1003
    node.straight.stop.assert_called_once_with('follow_mode_changing')
    node.session.select_follow_mode.assert_called_once_with(0, 100., follow_gait=0x1003)
    assert node.straight.follow_gait == 0x1003
    assert node.auto.inhibited == inhibited
    node.session.request_assist.assert_not_called()


def test_automatic_stairs_follow_waits_for_gait_then_starts_without_click(tmp_path):
    node = callback_class()()
    node.follow_mode = FollowMode(tmp_path/'mode.json'); node.follow_mode.save('normal_stairs')
    node.auto = AutoFollow({'enabled': True, 'exclusive_control': True}, tmp_path/'stop.json')
    node.auto.follow_mode = 0
    node.auto_owned_mode = False
    node.straight = controller(); node.straight.stop()
    node.test_target_reason = None
    node.session = session()
    node.test_allowed = lambda: True
    node.start_follow = Mock(return_value=SimpleNamespace(success=True))
    for i in range(13):
        now = 100.+i*.1
        node.session._state = replace(ready(now), mode=0, stationary_since=99.)
        node.straight.bearing_deg = 0.
        node.straight.direction_context = context(now, 0., 12.)
        node.automatic_tick(now, node.session._state)
    assert node.session.assist_status() == 'queued'
    node.start_follow.assert_not_called()
    node.straight.direction_context = context(101.3, 0., 12.)
    state = replace(ready(101.3), mode=0, gait=0x1003, stationary_since=99.)
    node.automatic_tick(101.3, state)
    node.start_follow.assert_not_called()  # socket thread must finish acknowledgement first
    node.session.assist_result = 'stairs_mode_ready'
    node.automatic_tick(101.3, state)
    node.start_follow.assert_called_once()
