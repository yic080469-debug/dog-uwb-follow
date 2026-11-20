"""Regression tests for continuous far following across rear NLOS, degraded handoff, elevation spikes, and negative slope jitter."""
import json
import math
from dataclasses import replace
from pathlib import Path

import pytest

from m20_follow.adaptive_forward import AdaptiveForward
from m20_follow.range_filter import FollowRangeFilter
from m20_follow.straight_test import StraightTest
from m20_follow.tracking_continuity import TrackingContinuity
from test_direction_acquisition import PROFILES
from test_far_follow_continuity import frame, guard, pipeline
from test_native import ready
from test_turn_forward import context


@pytest.mark.parametrize('profile', PROFILES)
def test_continuous_rear_nlos_bounces_keep_far_follow_uninterrupted(profile):
    _, mode, gait = profile
    f = StraightTest(5435, 5435)
    f.follow_mode, f.follow_gait = mode, gait
    g, continuity = guard(), TrackingContinuity()
    f.confirm(100.)
    outputs = []
    nlos_count = 0
    # Simulate 4+ seconds of continuous rear NLOS multipath bouncing every 0.1-0.2s
    # while front anchor B smoothly tracks a walking target at 2.5 -> 3.5 m.
    a_offsets = [0.6, 2.2, 3.1, 1.4, 2.8, 4.0, 1.9, 3.5]
    for i in range(140):
        now = 100. + i * .05
        b_dist = 2.5 + min(1.0, i * .01)
        a_dist = b_dist + (a_offsets[(i // 2) % len(a_offsets)] if i > 30 else 0.6)
        if i == 20:
            assert f.start(now, replace(ready(now), mode=mode, gait=gait, yaw=0.), [])[0]
        x, reason, raw, c = pipeline(f, g, continuity, now, b_dist, a_dist)
        if c.get('rear_nlos_ignored'):
            nlos_count += 1
        if i > 35:
            outputs.append(x)
    assert nlos_count >= 10
    assert min(outputs) >= .45


def test_rear_nlos_during_settling_does_not_reset_settling_but_still_requires_full_settle():
    g = guard()
    # Start clean front candidate, then A bounces NLOS while remaining firmly > B + 0.2m
    reasons = []
    for i in range(15):
        now = 100. + i * .05
        a_dist = 3.5 + (1.8 if i in (3, 6, 9) else 0.0)
        r = g.update(frame(now, 2.5), frame(now, a_dist), now)
        reasons.append(r)
    # Initial samples must still settle (0.6s), never skip settling immediately
    assert reasons[0] == "test_front_rear_settling"
    assert reasons[5] == "test_front_rear_settling"
    # After 0.6s (i >= 12), settling completes cleanly despite A NLOS bounces
    assert reasons[-1] is None
    assert g.detail["phase"] == "front"


@pytest.mark.parametrize('case', ['a_to_ambiguous', 'a_to_rear', 'rear_to_front_jump', 'b_jump', 'both_jump', 'near_a', 'near_b'])
def test_rear_nlos_guard_never_masks_real_faults_or_direction_flips(case):
    g = guard()
    if case == 'rear_to_front_jump':
        # Establish rear geometry first; a sudden A jump up must NOT be treated as front NLOS
        assert g.update(frame(100.0, 2.5), frame(100.0, 1.8), 100.0) == "test_target_behind"
        r = g.update(frame(100.05, 2.5), frame(100.05, 3.5), 100.05)
        assert r == "test_front_rear_range_jump"
        return
    # Establish confirmed front track
    for i in range(15):
        now = 100. + i * .05
        assert g.update(frame(now, 2.5), frame(now, 3.2), now) in (None, "test_front_rear_settling")
    assert g.detail["phase"] == "front"
    now = 100.75
    if case == 'a_to_ambiguous':
        r = g.update(frame(now, 2.5), frame(now, 2.6), now)
    elif case == 'a_to_rear':
        r = g.update(frame(now, 2.5), frame(now, 1.8), now)
    elif case == 'b_jump':
        r = g.update(frame(now, 4.0), frame(now, 4.6), now)
    elif case == 'both_jump':
        r = g.update(frame(now, 4.0), frame(now, 5.5), now)
    elif case == 'near_a':
        r = g.update(frame(now, 2.5), frame(now, 0.45), now)
    elif case == 'near_b':
        r = g.update(frame(now, 0.45), frame(now, 3.2), now)
    assert r == "test_front_rear_range_jump"
    assert g.detail["phase"] == "range_jump"


def test_degraded_does_not_zero_lock_after_brief_wait_when_previously_moving():
    f = StraightTest(5435, 5435)
    assert f.start(100., replace(ready(100.), yaw=0.), [])[0]
    # Drive on confirmed dual-station front so forward output reaches >= 0.45
    for i in range(1, 10):
        now = 100. + i * .05
        f.direction_context = context(now, 0., 3.0)
        f.bearing_deg, f.elevation_deg, f.target_sample_at = 0., 0., now
        x = f.step(now, replace(ready(now), yaw=0.), None, 3.0, True)
    assert x >= .45
    # Single-tick target wait zeroes self.fraction
    assert f.step(100.50, replace(ready(100.50), yaw=0.), "test_front_rear_unavailable", 3.0, True) == 0.
    assert f.fraction == 0.
    # Next tick enters degraded continuity within 1s: must resume at <=0.45 instead of deadlocking at 0
    f.direction_context = {**context(100.55, 0., 3.0), "phase": "front_single", "degraded": True}
    f.bearing_deg, f.elevation_deg, f.target_sample_at = 0., 0., 100.55
    x_deg = f.step(100.55, replace(ready(100.55), yaw=0.), None, 3.0, True)
    assert x_deg == .45


def test_degraded_still_blocks_launch_from_rest_or_after_distance_stop():
    f = StraightTest(5435, 5435)
    assert f.start(100., replace(ready(100.), yaw=0.), [])[0]
    for i in range(1, 10):
        now = 100. + i * .05
        f.direction_context = context(now, 0., 3.0)
        f.bearing_deg, f.elevation_deg, f.target_sample_at = 0., 0., now
        f.step(now, replace(ready(now), yaw=0.), None, 3.0, True)
    assert f.fraction >= .45
    # Distance stop clears confirmed_fraction memory
    assert f.step(100.50, replace(ready(100.50), yaw=0.), None, 0.5, True) == 0.
    # Re-entering degraded immediately after a proximity stop must NOT resume on 1 station
    for i in range(1, 5):
        now = 100.50 + i * .05
        f.direction_context = {**context(now, 0., 3.0), "phase": "front_single", "degraded": True}
        f.bearing_deg, f.elevation_deg, f.target_sample_at = 0., 0., now
        assert f.step(now, replace(ready(now), yaw=0.), None, 3.0, True) == 0.


def test_continuity_heading_tolerance_allows_gentle_turn_and_rejects_large_turn():
    c = TrackingContinuity()
    b0 = frame(100., 3.)
    c.apply(100., True, None, None, context(100., 0., 3.), 0., 3., 0., {'B': b0})
    # 25 deg gentle turn within 1s degraded window is allowed
    reason_ok, ctx_ok = c.apply(
        100.2, True, None, 'test_front_rear_unavailable',
        {**context(100.2, 0., 3.), 'phase': 'unavailable', 'A_distance_m': None},
        0., 3., math.radians(25), {'B': frame(100.2, 3.)})
    assert reason_ok is None and ctx_ok.get('degraded') is True
    # 35 deg rotation exceeds 30 deg cap and must reject
    reason_bad, ctx_bad = c.apply(
        100.3, True, None, 'test_front_rear_unavailable',
        {**context(100.3, 0., 3.), 'phase': 'unavailable', 'A_distance_m': None},
        0., 3., math.radians(35), {'B': frame(100.3, 3.)})
    assert reason_bad == 'test_front_rear_unavailable' and not ctx_bad.get('degraded')


def test_range_filter_rejects_isolated_elevation_spike_but_preserves_sustained_out_of_corridor():
    filt = FollowRangeFilter({'B': 5435}, 5435)
    elevs = [5., 4., -78., 6., 75., 75.]
    filtered_elevs = []
    for i, el in enumerate(elevs):
        now = 100. + i * .05
        b = frame(now, 3.0)
        b['reference_adjusted']['elevation_deg'] = el
        out = filt.sample('B', b, now)
        filtered_elevs.append(out['reference_adjusted']['elevation_deg'])
    # Frame 2 (-78 deg isolated spike) is filtered to median(5, 4, -78) = 4.0
    assert filtered_elevs[2] == 4.0
    # Frame 3 (6 deg after spike) is median(4, -78, 6) = 4.0
    assert filtered_elevs[3] == 4.0
    # Frame 5 (two consecutive 75 deg samples) passes through as 75.0 so corridor check still stops
    assert filtered_elevs[5] == 75.0


def test_adaptive_forward_far_range_attenuates_negative_slope_without_false_stop():
    # Far range (3.2m) with moderate negative slope (~ -0.5 m/s): should attenuate catchup, not stop
    f_far = AdaptiveForward()
    dists = [3.40, 3.37, 3.35, 3.32, 3.30, 3.27, 3.25, 3.22, 3.20]
    for i, d in enumerate(dists):
        now = 100. + i * .05
        out = f_far.step(now, now, d, 0., 0., replace(ready(now), vx=0., vy=0.))
    assert f_far.detail['speed_estimate_ready'] is True
    assert f_far.detail['radial_speed_mps'] < -0.3
    assert f_far.detail['phase'] == 'catching_up'
    assert out >= .45

    # Far range (3.2m) with rapid approach (~ -1.5 m/s): must still zero catchup
    f_rapid = AdaptiveForward()
    dists_fast = [3.95, 3.875, 3.80, 3.725, 3.65, 3.575, 3.50, 3.425, 3.35]
    for i, d in enumerate(dists_fast):
        now = 100. + i * .05
        out_fast = f_rapid.step(now, now, d, 0., 0., replace(ready(now), vx=0., vy=0.))
    assert f_rapid.detail['radial_speed_mps'] < -1.2
    assert out_fast == 0.

    # Near/mid range (1.6m < 2.2m) with moderate negative slope (~ -0.5 m/s): must stop immediately
    f_mid = AdaptiveForward()
    dists_mid = [1.80, 1.77, 1.75, 1.72, 1.70, 1.67, 1.65, 1.62, 1.60]
    for i, d in enumerate(dists_mid):
        now = 100. + i * .05
        out_mid = f_mid.step(now, now, d, 0., 0., replace(ready(now), vx=0., vy=0.))
    assert f_mid.detail['radial_speed_mps'] < -0.3
    assert out_mid == 0.


def test_config_elevation_offset_is_zeroed_for_anchor_b():
    cfg = json.loads((Path(__file__).parents[1] / "config.json").read_text(encoding="utf-8"))
    assert cfg["anchors"]["B"]["elevation_offset_deg"] == 0.0
