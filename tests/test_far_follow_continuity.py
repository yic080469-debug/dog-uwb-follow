"""No repeated speed warm-up stops while a confirmed far front target is valid."""
import math
from dataclasses import replace

import pytest

from helpers import config_dict
from uwb_follow.config import parse_config
from m20_follow.adaptive_forward import AdaptiveForward
from m20_follow.front_rear import FrontRearGuard
from m20_follow.straight_test import StraightTest
from m20_follow.tracking_continuity import TrackingContinuity
from test_direction_acquisition import PROFILES
from test_native import ready
from test_straight_test import anchor
from test_turn_forward import context


def guard():
    cfg = parse_config(config_dict())
    a, b = (replace(x, anchor_id=5435) for x in cfg.anchors)
    return FrontRearGuard(b, a, 5435)


def frame(now, distance):
    return anchor(distance, sequence_id=round(now*1000), data_age_ms=0., raw_age_ms=0.)


def pipeline(f, g, continuity, now, b_distance, a_distance, bearing=0., **changes):
    b, a = frame(now, b_distance), frame(now, a_distance)
    b['reference_adjusted']['azimuth_deg'] = bearing
    b_reason, distance = f.target(b, now)
    direction_reason = g.update(b, a, now)
    c = {**g.detail, 'pair_at': now, 'B_azimuth_deg': bearing, 'B_elevation_deg': 0.}
    effective, c = continuity.apply(now, f.active, b_reason, direction_reason,
                                    c, f.bearing_deg, distance, 0., {'A': a, 'B': b})
    f.direction_context = c
    state = replace(ready(now), mode=f.follow_mode, gait=f.follow_gait, yaw=0., **changes)
    x = f.step(now, state, effective, distance, True)
    return x, effective, direction_reason, c


@pytest.mark.parametrize('profile', PROFILES)
@pytest.mark.parametrize('distance', [2., 3., 4., 6.])
def test_rear_only_range_spikes_do_not_turn_far_follow_into_short_bursts(profile, distance):
    _, mode, gait = profile
    f = StraightTest(5435, 5435); f.follow_mode, f.follow_gait = mode, gait
    g, continuity = guard(), TrackingContinuity()
    f.confirm(100.)
    outputs = []
    nlos_absorbed = 0
    for i in range(220):
        now = 100.+i*.05
        # A pair of rear-only spikes every .8s; B remains consistent and front.
        a_distance = distance+.5+(1. if i > 45 and i % 16 == 1 else 0.)
        if i == 20:
            assert f.start(now, replace(ready(now), mode=mode, gait=gait, yaw=0.), [])[0]
        x, reason, raw, c = pipeline(f, g, continuity, now, distance, a_distance)
        if c.get('rear_nlos_ignored'):
            nlos_absorbed += 1
            assert reason is None and x >= .45
        if i > 35: outputs.append(x)
    assert nlos_absorbed > 0
    assert min(outputs) > 0.


@pytest.mark.parametrize('fault', ['B_jump', 'both_jump', 'rear', 'near', 'large_bearing', 'invalid_B', 'expired'])
def test_rear_spike_bridge_never_overrides_front_fault_or_expired_confidence(fault):
    c = TrackingContinuity()
    b = frame(100., 3.)
    c.apply(100., True, None, None, context(100., 0., 3.), 0., 3., 0., {'B': b})
    now, bearing, b_reason = 100.1, 0., None
    detail = {**context(now, 0., 3.), 'phase': 'range_jump', 'jumped_anchors': ['A']}
    if fault == 'B_jump': detail['jumped_anchors'] = ['B']
    if fault == 'both_jump': detail['jumped_anchors'] = ['A', 'B']
    if fault == 'rear': detail['A_distance_m'] = 2.
    if fault == 'near': detail['A_distance_m'] = .5
    if fault == 'large_bearing': bearing = 46.
    if fault == 'invalid_B': b_reason = 'test_range_reacquiring'
    if fault == 'expired': now = 101.1
    reason, result = c.apply(now, True, b_reason, 'test_front_rear_range_jump',
                             detail, bearing, 3., 0., {'B': frame(now, 3.)})
    assert reason == 'test_front_rear_range_jump' and not result.get('degraded')


def test_rear_spikes_do_not_renew_dual_confidence_or_accelerate_from_zero():
    c = TrackingContinuity()
    c.apply(100., True, None, None, context(100., 0., 3.), 0., 3., 0., {'B': frame(100., 3.)})
    f = StraightTest(5435, 5435)
    assert f.start(100., ready(), [])[0]
    for i in range(1, 15):
        now = 100.+i*.1
        detail = {**context(now, 0., 3.), 'phase': 'range_jump', 'jumped_anchors': ['A']}
        reason, detail = c.apply(now, True, None, 'test_front_rear_range_jump',
                                  detail, 0., 3., 0., {'B': frame(now, 3.)})
        f.direction_context = detail
        f.target_sample_at, f.bearing_deg, f.elevation_deg = now, 0., 0.
        assert f.step(now, replace(ready(now), yaw=0.), reason, 3., True) == 0.
    assert reason == 'test_front_rear_range_jump' and c.trusted[0] == 100.


@pytest.mark.parametrize('distance', [2., 3., 4., 6.])
def test_confirmed_far_range_can_start_catching_up_before_full_speed_estimate(distance):
    f = AdaptiveForward()
    outputs = [f.step(100.+i*.05, 100.+i*.05, distance, 0., 0., ready(100.+i*.05))
               for i in range(3)]
    assert outputs[:2] == [0., 0.]
    assert .45 <= outputs[2] <= .9
    assert f.detail['phase'] == 'range_catching_up' and not f.detail['speed_estimate_ready']


@pytest.mark.parametrize('case', ['near', 'side', 'elevation', 'stale', 'replay', 'jump', 'nonfinite'])
def test_range_catchup_does_not_bypass_invalid_or_uncertain_input(case):
    f = AdaptiveForward()
    for i in range(3):
        now = 100.+i*.05
        at, d, az, el = now, 3., 0., 0.
        if case == 'near': d = 1.7
        if case == 'side': az = 46.
        if case == 'elevation': el = 46.
        if case == 'stale': at = now-.31
        if case == 'replay': at = 100.
        if case == 'jump': d += i
        if case == 'nonfinite': d = math.nan
        assert f.step(now, at, d, az, el, ready(now)) == 0.


def test_real_front_range_jump_still_stops_and_near_stop_is_immediate():
    f, g, c = StraightTest(5435, 5435), guard(), TrackingContinuity()
    f.start(100., replace(ready(), yaw=0.), [])
    for i in range(1, 40): pipeline(f, g, c, 100.+i*.05, 3., 3.5)
    assert f.fraction > 0.
    x, reason, _, _ = pipeline(f, g, c, 102., 5., 3.5)
    assert x == 0. and reason is not None
    x, reason, _, _ = pipeline(f, g, c, 102.05, .5, 3.5)
    assert x == 0.
