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


def test_stair_sender_uses_normal_limits_and_wrong_gait_invalidates_epoch():
    s = session(actual=(0, 0x1003))
    s.confirm_test_control(100.)
    assert s.start_test_control(100., None)
    s.set_test_axis(.9, 100., s._state.fault_epoch, None, yaw=.9)
    assert s.permitted_test_axes(100.01) == (.9, .9)
    message = basic(mode=0, ooa=None)
    message['Items']['BasicStatus']['Gait'] = 0x1003
    state = update_state(s._state, message, 100.02, native=True, follow_mode=0, follow_gait=0x1003)
    assert state.fault_epoch == s._state.fault_epoch
    message['Items']['BasicStatus']['Gait'] = 0x1001
    s._state = update_state(state, message, 100.03, native=True, follow_mode=0, follow_gait=0x1003)
    assert s.permitted_test_axes(100.04) == (0., 0.)


def controller(gait=0x1003):
    f = StraightTest(5435, 5435)
    f.follow_mode, f.follow_gait = 0, gait
    assert f.start(100., replace(ready(), mode=0, gait=gait), [])[0]
    return f


def step(f, now, bearing=0., reason=None, changes=None):
    f.direction_context = {**context(now, bearing, 12.), **(changes or {})}
    f.bearing_deg, f.elevation_deg, f.target_sample_at = bearing, 0., now
    f.step(now, replace(ready(now), mode=0, gait=f.follow_gait, yaw=0.), reason, 12., True)
    return f.fraction, f.yaw_fraction


@pytest.mark.parametrize('bearing', [-85., -40., -25., 0., 25., 40., 85.])
def test_stairs_and_normal_have_identical_forward_and_turn_outputs(bearing):
    normal, stairs = controller(0x1001), controller(0x1003)
    outputs = []
    for i in range(1, 61):
        now = 100.+i*.05
        expected = step(normal, now, bearing)
        actual = step(stairs, now, bearing)
        assert actual == expected
        assert stairs.reason == normal.reason
        outputs.append(actual)
    assert stairs.max_fraction == normal.max_fraction == .9
    assert stairs.max_yaw_fraction == normal.max_yaw_fraction == .9
    if bearing == 0.:
        assert max(x for x, _ in outputs) > .3
    if abs(bearing) == 40.:
        assert max(abs(yaw) for _, yaw in outputs) > .2


def test_stairs_and_normal_share_blind_search_and_stop_limit():
    normal, stairs = controller(0x1001), controller(0x1003)
    for now in (100.01, 100.11, 100.22):
        assert step(stairs, now, 40.) == step(normal, now, 40.)
    assert step(stairs, 100.3, 50.) == step(normal, 100.3, 50.)
    lost = {'phase': 'unavailable', 'pair_at': None,
            'A_distance_m': None, 'B_distance_m': None}
    assert step(stairs, 100.4, 50., 'test_tag_unavailable', lost) == (0., .5)
    assert step(normal, 100.4, 50., 'test_tag_unavailable', lost) == (0., .5)
    assert stairs.reason == normal.reason == 'test_side_blind_search'
    assert step(stairs, 112.4, 50., 'test_tag_unavailable', lost) == (0., 0.)
    assert step(normal, 112.4, 50., 'test_tag_unavailable', lost) == (0., 0.)
    assert stairs.reason == normal.reason == 'test_side_search_limit'


def test_no_recent_direction_means_stairs_and_normal_both_wait_without_rotation():
    for gait in (0x1001, 0x1003):
        f = controller(gait)
        assert step(f, 100.05, reason='test_tag_unavailable',
                    changes={'phase': 'unavailable', 'pair_at': None,
                             'A_distance_m': None, 'B_distance_m': None}) == (0., 0.)
        assert f.active and f.reason == 'test_waiting_target'


def test_stairs_and_normal_share_rear_turnaround():
    normal, stairs = controller(0x1001), controller(0x1003)
    outputs = []
    for now in (100.01, 100.11, 100.22, 100.42, 100.52, 100.62, 100.72):
        change = {'phase': 'rear', 'A_distance_m': 11.6,
                  'A_azimuth_deg': 0., 'A_elevation_deg': 0.}
        actual = step(stairs, now, 0., 'test_target_behind', change)
        assert actual == step(normal, now, 0., 'test_target_behind', change)
        assert stairs.reason == normal.reason
        outputs.append(actual)
    assert any(abs(yaw) > .2 for _, yaw in outputs)
    assert stairs.rear_turn.detail is not None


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
