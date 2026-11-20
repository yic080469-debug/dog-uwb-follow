"""Regression tests for unified proximity guard, ultra-close blind-search block, hysteresis, and 0.8m dynamic braking."""
import math
from dataclasses import replace

import pytest

from m20_follow.proximity import (
    APPROACH_CAP_M,
    PROXIMITY_RELEASE_M,
    PROXIMITY_STOP_M,
    PROXIMITY_WALK_AWAY_M,
    ProximityGuard,
    brake_distance_m,
)
from m20_follow.straight_test import StraightTest
from test_direction_acquisition import PROFILES
from test_native import ready
from test_turn_forward import context


def raw_anchor(anchor_id, raw_d, adj_d, *, range_valid=True, age=10.0, tag_id=5435, **extra):
    return {
        "configured_anchor_id": anchor_id,
        "anchor_id": anchor_id,
        "tag_id": tag_id,
        "reader_alive": True,
        "reader_error": None,
        "reject_reason": None,
        "reacquire_remaining": 0,
        "data_age_ms": age,
        "raw_age_ms": age,
        "distance_m": raw_d,
        "reference_adjusted": {
            "range_valid": range_valid,
            "distance_m": adj_d,
            "azimuth_deg": 0.0,
            "elevation_deg": 0.0,
        },
        **extra,
    }


def test_ultra_close_invalid_range_still_triggers_proximity_and_blocks_blind_search():
    """Reproduce the 2026-11-18 near-distance bug: B raw=0.38m, adj=0.05m (range_valid=False) must NOT blind-search."""
    guard = ProximityGuard({"A": 5436, "B": 5435}, 5435)
    f = StraightTest(5435, 5435)
    assert f.start(100., replace(ready(100.), yaw=0.), [])[0]
    # Establish side-search direction history at 2.0m, 40 deg, then enter side search at 50 deg
    for now in (100.01, 100.11, 100.22):
        f.direction_context = context(now, 40., 2.0)
        f.bearing_deg, f.elevation_deg, f.target_sample_at = 40., 0., now
        f.proximity_context = guard.update(now, {
            "A": raw_anchor(5436, 2.4, 2.4),
            "B": raw_anchor(5435, 2.33, 2.0),
        })
        f.step(now, replace(ready(now), yaw=0.), None, 2.0, True)
    # Person steps ultra-close: B raw=0.38m -> adj=0.05m -> range_valid=False -> FrontRear unavailable!
    prox = guard.update(100.35, {
        "A": raw_anchor(5436, 1.1, 1.1),
        "B": raw_anchor(5435, 0.38, 0.05, range_valid=False),
    })
    assert prox["active"] is True and prox["near_now"] is True and prox["trigger_anchor"] == "B"
    f.proximity_context = prox
    f.direction_context = {"phase": "unavailable", "pair_at": None, "A_distance_m": None, "B_distance_m": None}
    f.bearing_deg = None
    x = f.step(100.35, replace(ready(100.35), yaw=0.), "test_front_rear_unavailable", None, True)
    assert x == 0.0
    assert f.yaw_fraction == 0.0
    assert f.reason == "test_distance_stop"
    assert f.side_search.detail is None


@pytest.mark.parametrize("profile", PROFILES)
def test_proximity_guard_aborts_active_side_search_and_rear_turn(profile):
    _, mode, gait = profile
    guard = ProximityGuard({"A": 5436, "B": 5435}, 5435)
    f = StraightTest(5435, 5435)
    f.follow_mode, f.follow_gait = mode, gait
    assert f.start(100., replace(ready(100.), mode=mode, gait=gait, yaw=0.), [])[0]
    # Enter active side search first
    for now in (100.01, 100.11, 100.22):
        f.direction_context = context(now, 40., 2.0)
        f.bearing_deg, f.elevation_deg, f.target_sample_at = 40., 0., now
        f.step(now, replace(ready(now), mode=mode, gait=gait, yaw=0.), None, 2.0, True)
    f.direction_context = context(100.3, 55., 2.0)
    f.bearing_deg, f.elevation_deg, f.target_sample_at = 55., 0., 100.3
    f.step(100.3, replace(ready(100.3), mode=mode, gait=gait, yaw=0.), None, 2.0, True)
    assert f.yaw_fraction != 0.0 and f.side_search.detail is not None
    # Now person moves within <= 0.5m
    f.proximity_context = guard.update(100.35, {
        "A": raw_anchor(5436, 0.9, 0.9),
        "B": raw_anchor(5435, 0.80, 0.47),
    })
    x = f.step(100.35, replace(ready(100.35), mode=mode, gait=gait, yaw=0.), None, 0.47, True)
    assert x == 0.0 and f.yaw_fraction == 0.0 and f.reason == "test_distance_stop"
    assert f.side_search.detail is None


def test_hysteresis_latches_at_0_5m_rejects_sway_and_releases_at_0_8m_or_sustained_0_6m_walkaway():
    guard = ProximityGuard({"A": 5436, "B": 5435}, 5435)
    # Trigger latch at <= 0.5m
    p = guard.update(100.0, {"A": raw_anchor(5436, 1.0, 1.0), "B": raw_anchor(5435, 0.83, 0.50)})
    assert p["active"] is True
    # Swaying around 0.52 ~ 0.64m without steady outward growth must stay latched
    for i, d in enumerate([0.55, 0.62, 0.54, 0.63, 0.58, 0.61]):
        now = 100.1 + i * 0.1
        p = guard.update(now, {"A": raw_anchor(5436, d + 0.5, d + 0.5), "B": raw_anchor(5435, d + 0.33, d)})
        assert p["active"] is True
    # Reaching >= 0.8m releases immediately
    p = guard.update(100.8, {"A": raw_anchor(5436, 1.3, 1.3), "B": raw_anchor(5435, 1.13, 0.80)})
    assert p["active"] is False

    # Re-latch at 0.45m, then walk steadily away past 0.6m over 0.3s (3+ samples, growing >= 0.05m)
    assert guard.update(101.0, {"A": raw_anchor(5436, 1.0, 1.0), "B": raw_anchor(5435, 0.78, 0.45)})["active"] is True
    for i, d in enumerate([0.61, 0.64, 0.67, 0.70]):
        now = 101.1 + i * 0.12
        p = guard.update(now, {"A": raw_anchor(5436, d + 0.5, d + 0.5), "B": raw_anchor(5435, d + 0.33, d)})
    assert p["active"] is False


def test_dynamic_braking_starts_at_0_8m_when_chasing_and_prevents_lunge_bounce():
    assert math.isclose(brake_distance_m(0.0), PROXIMITY_STOP_M)
    assert 0.78 <= brake_distance_m(0.85) <= 0.82
    assert brake_distance_m(2.0) == 0.85

    f = StraightTest(5435, 5435)
    assert f.start(100., replace(ready(100.), yaw=0.), [])[0]
    # Build up normal far following at 2.0m
    for i in range(1, 10):
        now = 100. + i * 0.05
        f.direction_context = context(now, 0., 2.0)
        f.bearing_deg, f.elevation_deg, f.target_sample_at = 0., 0., now
        x = f.step(now, replace(ready(now), yaw=0., vx=0.85), None, 2.0, True)
    assert x >= 0.45
    # Inside 1.1m approach cap: cannot exceed 0.45
    f.direction_context = context(100.50, 0., 0.95)
    f.bearing_deg, f.elevation_deg, f.target_sample_at = 0., 0., 100.50
    x_cap = f.step(100.50, replace(ready(100.50), yaw=0., vx=0.85), None, 0.95, True)
    assert 0.0 < x_cap <= 0.45
    # At 0.79m while moving at 0.85 m/s -> brake_distance_m(0.85) ~= 0.7975m -> immediate zero!
    f.direction_context = context(100.55, 0., 0.79)
    f.bearing_deg, f.elevation_deg, f.target_sample_at = 0., 0., 100.55
    x_brake = f.step(100.55, replace(ready(100.55), yaw=0., vx=0.85), None, 0.79, True)
    assert x_brake == 0.0
    assert f.reason == "test_distance_brake"
    assert f.braking is True
    # Even after slowing down to vx=0.05 at 0.72m while person stands still, braking holds (no lunge)
    f.direction_context = context(100.60, 0., 0.72)
    f.bearing_deg, f.elevation_deg, f.target_sample_at = 0., 0., 100.60
    assert f.step(100.60, replace(ready(100.60), yaw=0., vx=0.05), None, 0.72, True) == 0.0
    # Once person moves back to >= 0.8m, braking releases
    f.direction_context = context(100.65, 0., 0.85)
    f.bearing_deg, f.elevation_deg, f.target_sample_at = 0., 0., 100.65
    f.step(100.65, replace(ready(100.65), yaw=0., vx=0.0), None, 0.85, True)
    assert f.braking is False


def test_active_target_keeps_history_across_proximity_pause_and_resumes_without_settling():
    f = StraightTest(5435, 5435)
    a_far = raw_anchor(5435, 2.33, 2.0)
    f.target(a_far, 99.0)
    assert f.target(a_far, 100.0)[0] is None
    assert f.start(100.0, replace(ready(100.0), yaw=0.), [])[0]
    # Person steps within 0.42m while active -> _target does NOT wipe stable_since
    r_near, d_near = f.target(raw_anchor(5435, 0.75, 0.42), 100.1)
    assert r_near is None and d_near == 0.42
    assert f.stable_since is not None
    # Step immediately stops due to <= 0.5m
    f.direction_context = context(100.1, 0., 0.42)
    assert f.step(100.1, replace(ready(100.1), yaw=0.), r_near, d_near, True) == 0.0
    assert f.reason == "test_distance_stop"
    # Person walks out to 0.70m -> NO 0.6s test_target_settling penalty!
    r_out, d_out = f.target(raw_anchor(5435, 1.03, 0.70), 100.2)
    assert r_out is None and d_out == 0.70


@pytest.mark.parametrize("fault", ["wrong_tag", "wrong_anchor", "stale", "reader_dead", "reject", "reacquire", "nonpositive_raw"])
def test_proximity_guard_ignores_invalid_or_stale_frames(fault):
    guard = ProximityGuard({"A": 5436, "B": 5435}, 5435)
    b = raw_anchor(5435, 0.40, 0.07, range_valid=False)
    if fault == "wrong_tag": b["tag_id"] = 9999
    if fault == "wrong_anchor": b["anchor_id"] = 9999
    if fault == "stale": b["data_age_ms"] = 301.0
    if fault == "reader_dead": b["reader_alive"] = False
    if fault == "reject": b["reject_reason"] = "bad"
    if fault == "reacquire": b["reacquire_remaining"] = 1
    if fault == "nonpositive_raw": b["distance_m"] = 0.0
    p = guard.update(100.0, {"A": raw_anchor(5436, 2.0, 2.0), "B": b})
    assert p["active"] is False and p["near_now"] is False
