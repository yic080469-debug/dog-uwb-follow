"""Turn assist permission and controller/sender regressions; no robot sockets."""
import math
from dataclasses import replace

import pytest

from m20_follow.straight_test import StraightTest
from m20_follow.turn_forward import turn_forward_fraction
from test_combined_axes import session
from test_native import ready


def context(now, bearing=40., distance=2.):
    return dict(phase="front", pair_at=now, A_distance_m=distance+.4,
                B_distance_m=distance, B_azimuth_deg=bearing,
                B_elevation_deg=0.)


def controller():
    f = StraightTest(5435, 5435)
    assert f.start(100., ready(), [])[0]
    return f


def step(f, now, bearing=40., distance=2., reason=None, changes=None):
    f.direction_context = {**context(now, bearing, distance), **(changes or {})}
    f.bearing_deg, f.elevation_deg, f.target_sample_at = bearing, 0., now
    return f.step(now, replace(ready(now), yaw=0.), reason, distance, True)


@pytest.mark.parametrize("bearing", [-90., -50., -20., 20., 50., 90.])
def test_valid_visible_front_turn_gets_ten_percent(bearing):
    assert turn_forward_fraction(100., math.copysign(.5, bearing), None,
                                 context(100., bearing), 100.) == .1


@pytest.mark.parametrize("changes", [
    {"phase": "rear"}, {"phase": "ambiguous"}, {"phase": "front_candidate"},
    {"phase": "front_single"}, {"phase": "unavailable"}, {"degraded": True},
    {"pair_at": 99.69}, {"pair_at": 100.01}, {"pair_at": None},
    {"A_distance_m": 1.5}, {"B_distance_m": 1.5}, {"B_distance_m": .5},
    {"A_distance_m": math.inf}, {"B_distance_m": math.nan},
    {"B_azimuth_deg": 10.}, {"B_azimuth_deg": 90.01},
    {"B_azimuth_deg": -40.}, {"B_elevation_deg": 45.01},
])
def test_uncertain_near_stale_and_wrong_direction_never_grant_forward(changes):
    c = {**context(100.), **changes}
    assert turn_forward_fraction(100., .5, None, c, 100.) == 0.


@pytest.mark.parametrize("reason", ["test_tag_unavailable", "test_target_settling",
    "test_range_reacquiring", "test_range_jump", "test_front_rear_ambiguous"])
def test_invalid_target_reason_cannot_grant_forward(reason):
    assert turn_forward_fraction(100., .5, reason, context(100.), 100.) == 0.


@pytest.mark.parametrize("sample", [99.69, 100.01, None, math.nan])
def test_old_or_invalid_b_sample_cannot_grant_forward(sample):
    assert turn_forward_fraction(100., .5, None, context(100.), sample) == 0.


@pytest.mark.parametrize("bearing", [-40., 40.])
def test_normal_turn_assists_during_speed_warmup_and_reaches_sender(bearing):
    f = controller()
    x = step(f, 100.05, bearing)
    assert 0. < x <= .1
    assert f.turn.detail["forward_assist_fraction"] == .1
    s = session(100.05)
    s.set_test_axis(x, 100.05, f.epoch, None, yaw=f.yaw_fraction)
    assert s.permitted_test_axes(100.06) == (x, f.yaw_fraction)
    assert step(f, 100.1, bearing, changes={"degraded": True}) == 0.


@pytest.mark.parametrize("sign", [-1., 1.])
def test_visible_side_turn_assists_and_loss_immediately_removes_forward(sign):
    f = controller()
    for now in (100.01, 100.11, 100.22):
        step(f, now, sign*40.)
    x = step(f, 100.3, sign*50.)
    assert x == .1 and f.yaw_fraction == sign*.5
    assert f.side_search.detail["forward_assist_fraction"] == .1
    # The real search may keep turning from its history, but must not creep.
    assert step(f, 100.4, sign*50., reason="test_front_rear_unavailable",
                changes={"phase": "unavailable", "pair_at": None,
                         "A_distance_m": None, "B_distance_m": None}) == 0.
    assert f.reason == "test_side_blind_search"
    assert f.yaw_fraction == sign*.5
    # Reacquisition near the person still does not authorize creeping.
    assert step(f, 100.5, sign*50., distance=1.4) == 0.
    assert step(f, 100.6, sign*5.) == 0. and f.yaw_fraction == 0.


def test_normal_follow_speed_is_not_capped_at_ten_percent():
    f = controller()
    outputs = [step(f, 100.+i*.05, 30., 3.) for i in range(1, 31)]
    assert max(outputs) >= .45


@pytest.mark.parametrize("fault", ["emergency", "mode", "stale", "disabled", "sender"])
def test_robot_and_sender_guards_remove_assist(fault):
    f = controller()
    assert step(f, 100.05) > 0.
    now = 100.1
    state = replace(ready(now), yaw=0.)
    if fault == "emergency": state = replace(state, hes=1)
    if fault == "mode": state = replace(state, mode=0)
    if fault == "stale": state = replace(state, motion_at=99.)
    assert f.step(now, state, None, 2., fault != "disabled",
                  sender_fault=fault == "sender") == 0.
    assert not f.active and f.fraction == f.yaw_fraction == 0.
