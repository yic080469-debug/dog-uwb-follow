"""Mode preparation overlaps post-stand acquisition without authorizing axes."""
import socket
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from m20_follow.follow_mode import FollowMode
from m20_follow.straight_test import StraightTest
from m20_follow.transport import Decoder, MODE, GAIT
from test_auto_stand import make_session, acquire, sample
from test_follow_mode import callback_class
from test_native import ready


def stood_node(tmp_path, name='assist'):
    node = callback_class()()
    node.auto, node.session = make_session(tmp_path)
    node.follow_mode = FollowMode(tmp_path/'mode.json')
    node.follow_mode.save(name)
    node.auto.follow_mode = node.session.follow_mode = node.follow_mode.value
    node.session.follow_gait = node.follow_mode.gait
    node.auto_owned_mode = False
    node.straight = StraightTest(5435, 5435)
    node.straight.follow_mode = node.follow_mode.value
    node.straight.follow_gait = node.follow_mode.gait
    node.test_allowed = lambda: True
    node.test_target_reason = 'test_target_outside_corridor'
    node.start_follow = Mock(return_value=SimpleNamespace(success=True))
    acquire(node.auto, node.session)
    node.session._stand_request = None
    node.session.stand_result = 'sent'
    source_mode = 0 if node.follow_mode.value == 2 else 2
    sample(node.auto, node.session, 101.2,
           state=replace(ready(101.2), mode=source_mode, stationary_since=101.2))
    assert node.auto.reason == 'stand_complete'
    return node, source_mode


def tick(node, now, *, state=None, walking=False):
    if state is not None:
        node.session._state = state
    node.auto.stand_input = {'ready': True, 'pair_at': now,
                             'reason': 'stand_tag_recognized'}
    node.test_target_reason = None if walking else 'test_target_outside_corridor'
    node.straight.direction_context = {'phase': 'front', 'pair_at': now,
        'A_distance_m': 3., 'B_distance_m': 2.,
        'B_azimuth_deg': 0., 'B_elevation_deg': 0. if walking else 85.}
    node.automatic_tick(now, node.session.state())


@pytest.mark.parametrize('name', ['assist', 'normal', 'normal_stairs'])
def test_mode_prepares_at_stationarity_before_walking_target_then_waits_to_follow(tmp_path, name):
    node, source = stood_node(tmp_path, name)
    # Standing, but the original 0.6 s settling period has not elapsed.
    tick(node, 101.7, state=replace(ready(101.7), mode=source, stationary_since=101.2))
    assert node.session.assist_status() == 'not_requested'
    # Walking geometry remains invalid. A new bound bracelet pair plus the
    # existing stationary guard can nevertheless queue a chassis mode request.
    tick(node, 101.85, state=replace(ready(101.85), mode=source, stationary_since=101.2))
    assert node.session.assist_status() == 'queued'
    wire, peer = socket.socketpair()
    try:
        node.session._mode_tick(wire, 101.86)
        packet = Decoder().feed(peer.recv(4096))[0]
        assert (packet['Type'], packet['Command']) == MODE
        assert packet['Items'] == {'Mode': node.follow_mode.value}
        node.session._state = replace(ready(101.9), mode=node.follow_mode.value,
                                      stationary_since=101.2)
        node.session._mode_tick(wire, 101.91)
        if name == 'normal_stairs':
            packet = Decoder().feed(peer.recv(4096))[0]
            assert (packet['Type'], packet['Command']) == GAIT
            assert packet['Items'] == {'GaitParam': node.follow_mode.gait}
            node.session._state = replace(node.session.state(), gait=node.follow_mode.gait,
                                          basic_at=101.95, motion_at=101.95)
            node.session._mode_tick(wire, 101.96)
        tick(node, 102., state=replace(ready(102.), mode=node.follow_mode.value,
                                      gait=node.follow_mode.gait))
        node.start_follow.assert_not_called()
        assert node.session.permitted_test_axes(102.) == (0., 0.)
        # A full new second of valid walking pairs is still required.
        for i in range(10):
            now = 102.1+i*.1
            tick(node, now, walking=True, state=replace(ready(now),
                 mode=node.follow_mode.value, gait=node.follow_mode.gait))
        node.start_follow.assert_not_called()
        tick(node, 103.11, walking=True, state=replace(ready(103.11),
             mode=node.follow_mode.value, gait=node.follow_mode.gait))
        node.start_follow.assert_called_once()
    finally:
        wire.close()
        peer.close()


@pytest.mark.parametrize('fault', ['missing_tag', 'stale_tag', 'old_pair', 'expired',
    'no_stand', 'moving', 'stale_robot', 'mode_1', 'emergency', 'charge', 'sleep', 'stopped'])
def test_early_preparation_cannot_bypass_posture_tag_and_robot_guards(tmp_path, fault):
    node, source = stood_node(tmp_path)
    now = 112. if fault == 'expired' else 102.
    state = replace(ready(now), mode=source)
    changes = {'moving': {'stationary_since': None, 'vx': .1},
        'stale_robot': {'motion_at': now-1.}, 'mode_1': {'mode': 1},
        'emergency': {'hes': 1}, 'charge': {'charge': 1}, 'sleep': {'sleep': 1}}
    state = replace(state, **changes.get(fault, {}))
    node.session._state = state
    node.auto.stand_input = {'ready': fault != 'missing_tag',
        'pair_at': now-.4 if fault == 'stale_tag' else 101.2 if fault == 'old_pair' else now,
        'reason': 'stand_tag_recognized'}
    if fault == 'no_stand':
        node.auto.stand_completed_at = None
    if fault == 'stopped':
        node.auto.inhibit('operator_disarmed')
    node.automatic_tick(now, state)
    node.start_follow.assert_not_called()
    assert node.session.assist_status() == 'not_requested'
    assert node.session.permitted_test_axes(now) == (0., 0.)


@pytest.mark.parametrize('reset', ['resume', 'manual', 'fault', 'restart'])
def test_handoff_permission_is_not_reused_after_reset(tmp_path, reset):
    node, source = stood_node(tmp_path)
    if reset == 'resume':
        node.auto.resume()
    elif reset == 'manual':
        node.auto.release_for_manual(101.3)
    elif reset == 'fault':
        node.auto.recover_after_fault(101.3, 'test_heading_jump')
    else:
        node.auto = type(node.auto)({'enabled': True, 'exclusive_control': True}, node.auto.path)
    tick(node, 105., state=replace(ready(105.), mode=source))
    assert node.auto.stand_completed_at is None
    assert node.session.assist_status() == 'not_requested'


def test_early_mode_preparation_keeps_retry_spacing_and_target_expiry(tmp_path):
    node, source = stood_node(tmp_path)
    tick(node, 102., state=replace(ready(102.), mode=source))
    assert node.auto.attempts == 1
    node.session._assist_request = None
    node.session.assist_result = 'native_mode_feedback_timeout'
    tick(node, 103., state=replace(ready(103.), mode=source))
    assert node.auto.attempts == 1 and node.session._assist_request is None
    tick(node, 107., state=replace(ready(107.), mode=source))
    assert node.auto.attempts == 2 and node.session.assist_status() == 'queued'
    node.session._assist_request = None
    node.session.assist_result = 'native_mode_feedback_timeout'
    tick(node, 112., state=replace(ready(112.), mode=source))
    assert node.auto.attempts == 2 and node.session._assist_request is None
