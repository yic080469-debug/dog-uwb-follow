"""Acquire directly from the side/rear; align before granting translation."""
import math
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from m20_follow.auto_follow import AutoFollow
from m20_follow.follow_mode import FollowMode
from m20_follow.straight_test import StraightTest
from test_follow_mode import callback_class
from test_native import ready
from test_straight_test import anchor


PROFILES = [('assist', 2, 0x1001), ('normal', 0, 0x1001),
            ('normal_stairs', 0, 0x1003)]


def context(now, bearing, phase='front'):
    return dict(phase=phase, pair_at=now, A_distance_m=3.4 if phase == 'front' else 3.,
                B_distance_m=3.4 if phase == 'rear' else 3.,
                A_azimuth_deg=bearing, A_elevation_deg=0.,
                B_azimuth_deg=bearing, B_elevation_deg=0.)


def sample(f, now, bearing, phase='front', yaw=0., reason=None, changes=None, distance=3.):
    frame = anchor(distance, sequence_id=round(now*1000), data_age_ms=0, raw_age_ms=0,
                   reference_adjusted=dict(range_valid=True, distance_m=distance,
                                           azimuth_deg=bearing, elevation_deg=0.))
    b_reason, distance = f.target(frame, now)
    ranges = {'A_distance_m': distance + (.4 if phase == 'front' else 0.),
              'B_distance_m': distance + (.4 if phase == 'rear' else 0.)}
    f.direction_context = {**context(now, bearing, phase), **ranges, **(changes or {})}
    reason = {'rear': 'test_target_behind',
              'ambiguous': 'test_front_rear_ambiguous'}.get(phase, b_reason) if reason is None else reason
    state = replace(ready(now), mode=f.follow_mode, gait=f.follow_gait, yaw=yaw)
    if f.active:
        f.step(now, state, reason, distance, True)
    return state, reason


@pytest.mark.parametrize('profile', PROFILES)
@pytest.mark.parametrize('bearing', [-160., -100., -90., -75., 75., 90., 100., 160.])
@pytest.mark.parametrize('phase', ['front', 'ambiguous', 'rear'])
def test_automatic_acquisition_starts_without_front_history(tmp_path, profile, bearing, phase):
    name, mode, gait = profile
    node = callback_class()()
    node.follow_mode = FollowMode(tmp_path/'mode.json'); node.follow_mode.save(name)
    node.auto = AutoFollow({'enabled': True, 'exclusive_control': True}, tmp_path/'stop.json')
    node.auto.follow_mode = mode
    node.auto_owned_mode = False
    node.straight = f = StraightTest(5435, 5435)
    f.follow_mode, f.follow_gait = mode, gait
    node.test_allowed = lambda: True
    node.session = Mock()
    node.session.assist_status.return_value = 'ready'

    def start(*_):
        f.confirm(now)
        blockers = f.blockers(now, state, node.test_target_reason, True)
        ok, message = f.start(now, state, blockers)
        return SimpleNamespace(success=ok, message=message)

    node.start_follow = Mock(side_effect=start)
    for i in range(36):
        now = 100.+i*.1
        state, node.test_target_reason = sample(f, now, bearing, phase)
        node.automatic_tick(now, state)
        assert f.fraction == 0.  # no 10% creep while acquiring/alignment
        if f.yaw_fraction:
            break
    node.start_follow.assert_called_once()
    assert f.active and not node.auto.inhibited
    expected = (-1. if bearing > 0 else 1.) if phase == 'rear' else math.copysign(1., bearing)
    assert f.yaw_fraction*expected > 0.


@pytest.mark.parametrize('profile', PROFILES)
@pytest.mark.parametrize('sign', [-1., 1.])
def test_side_alignment_then_forward_and_later_turn_assist(profile, sign):
    _, mode, gait = profile
    f = StraightTest(5435, 5435); f.follow_mode, f.follow_gait = mode, gait
    for i in range(8):
        now = 100.+i*.1
        state, reason = sample(f, now, sign*110.)
    f.confirm(now)
    assert f.start(now, state, f.blockers(now, state, reason, True))[0]
    for i in range(1, 6):
        now = 100.7+i*.1
        sample(f, now, sign*110., yaw=sign*.02*i)
        assert f.fraction == 0.
    assert f.yaw_fraction*sign > 0.
    for i in range(1, 11):
        now = 101.2+i*.1
        sample(f, now, sign*5., yaw=sign*.2)
        assert f.fraction == 0. or f.last_side_search is not None
    assert f.last_side_search['stop_reason'] == 'test_side_search_complete'
    assert not f.align_before_forward
    outputs = []
    for i in range(1, 16):
        sample(f, 102.2+i*.1, 0., yaw=sign*.2)
        outputs.append(f.fraction)
    assert max(outputs) >= .45
    sample(f, 103.8, sign*30., yaw=sign*.2)
    assert f.turn.detail['forward_assist_fraction'] == .1


@pytest.mark.parametrize('changes,reason', [
    ({'pair_at': 99.69}, 'test_front_rear_ambiguous'),
    ({'pair_at': 100.01}, 'test_front_rear_ambiguous'),
    ({'B_distance_m': .5}, 'test_front_rear_ambiguous'),
    ({'A_distance_m': None}, 'test_front_rear_ambiguous'),
    ({'B_azimuth_deg': 0.}, 'test_front_rear_ambiguous'),
    ({'B_azimuth_deg': math.nan}, 'test_front_rear_ambiguous'),
    ({'B_azimuth_deg': 181.}, 'test_front_rear_ambiguous'),
    ({'B_elevation_deg': 60.01}, 'test_front_rear_ambiguous'),
    ({'degraded': True}, 'test_front_rear_ambiguous'),
    ({}, 'test_front_rear_range_jump'), ({}, 'test_front_rear_desync'),
])
def test_unreliable_side_geometry_does_not_authorize_start(changes, reason):
    f = StraightTest(5435, 5435); f.confirm(100.)
    f.direction_context = {**context(100., 100., 'ambiguous'), **changes}
    assert not f.acquisition_ready(100., reason)
    assert reason in f.blockers(100., ready(), reason, True)


def test_replayed_pairs_and_side_sign_flips_cannot_start_rotation():
    from m20_follow.side_search import SideSearch
    s = SideSearch()
    for i in range(8):
        now = 100.+i*.02
        c = context(100., 100., 'ambiguous')
        assert s.step(now, 0., c, 'test_front_rear_ambiguous')[1] == 0.
    s = SideSearch()
    for i in range(10):
        now = 100.+i*.1
        c = context(now, 100. if i % 2 else -100., 'ambiguous')
        assert s.step(now, 0., c, 'test_front_rear_ambiguous')[1] == 0.


def test_alignment_cannot_finish_without_heading_feedback():
    from m20_follow.side_search import SideSearch
    s = SideSearch()
    result = s.step(100., math.nan, context(100., 0.), None, align_required=True)
    assert result == (True, 0., 'test_heading_invalid', True)


def test_bearing_beyond_front_never_leaks_translation_without_direction_geometry():
    f = StraightTest(5435, 5435)
    assert f.start(100., ready(), [])[0]
    f.fraction = .9
    for i in range(1, 8):
        now = 100.+i*.1
        f.bearing_deg, f.target_sample_at, f.elevation_deg = 110., now, 0.
        assert f.step(now, ready(now), None, 3., True) == 0.
        assert f.yaw_fraction == 0.


@pytest.mark.parametrize('new_bearing', [0., 12., 30.])
def test_target_moves_front_before_first_side_turn_does_not_get_stuck(new_bearing):
    f = StraightTest(5435, 5435)
    for i in range(8): state, reason = sample(f, 100.+i*.1, 100., 'ambiguous')
    f.confirm(100.7)
    assert f.start(100.7, state, f.blockers(100.7, state, reason, True))[0]
    for i in range(1, 6):
        sample(f, 100.7+i*.1, new_bearing)
        assert f.fraction == 0. or f.last_side_search is not None
    if new_bearing > 20.:
        assert f.yaw_fraction > 0.
    for i in range(1, 20): sample(f, 101.2+i*.1, 0.)
    assert not f.align_before_forward and f.last_side_search is not None
    assert f.fraction >= .45


def test_new_side_search_keeps_near_loss_and_bounded_search_stop():
    f = StraightTest(5435, 5435)
    for i in range(8):
        state, reason = sample(f, 100.+i*.1, 100., 'ambiguous')
    f.confirm(100.7)
    assert f.start(100.7, state, f.blockers(100.7, state, reason, True))[0]
    for i in range(1, 6): sample(f, 100.7+i*.1, 100., 'ambiguous', yaw=.02*i)
    assert f.yaw_fraction > 0.
    sample(f, 101.3, 100., 'ambiguous', yaw=.11, changes={'B_distance_m': .5})
    assert f.fraction == f.yaw_fraction == 0.
    sample(f, 101.4, 100., 'unavailable', yaw=.12, reason='test_tag_unavailable',
           changes={'pair_at': None, 'A_distance_m': None, 'B_distance_m': None})
    assert f.fraction == 0.
    sample(f, 113.5, 100., 'unavailable', yaw=.13, reason='test_tag_unavailable',
           changes={'pair_at': None, 'A_distance_m': None, 'B_distance_m': None})
    assert f.fraction == f.yaw_fraction == 0.
    assert f.reason == 'test_side_search_limit'
