"""Far targets remain subject to freshness, geometry and motion guards."""
import math
from dataclasses import replace

import pytest

from helpers import config_dict, location_bytes
from uwb_follow.config import ConfigError, parse_config
from uwb_follow.geometry import observation_to_body
from m20_follow.front_rear import FrontRearGuard
from m20_follow.rear_turn import RearTurn
from m20_follow.side_search import SideSearch
from m20_follow.straight_test import StraightTest
from m20_follow.tracking_continuity import TrackingContinuity
from m20_follow.turn_forward import turn_forward_fraction
from test_geometry import observation
from test_native import ready
from test_runtime import build_runtime
from test_straight_test import anchor
from test_turn_forward import context, controller, step


def unlimited_config():
    data = config_dict()
    for a in data['anchors'].values():
        a['max_range_m'] = None
    return parse_config(data)


@pytest.mark.parametrize('distance', [4.01, 8., 12., 100., 1000.])
def test_far_measurements_survive_parser_projection_and_follow_target(distance):
    config = unlimited_config()
    a = config.anchors[0]
    fix = observation_to_body(observation(distance), a, config.calibration)
    assert fix.valid and math.isfinite(fix.quality)
    f = StraightTest(5435, 5435)
    f.target(anchor(distance), 99.)
    reason, measured = f.target(anchor(distance), 100.)
    assert reason is None and measured == distance
    frame = anchor(distance)
    frame['configured_anchor_id'] = frame['anchor_id'] = a.anchor_id
    frame['tag_id'] = config.target.tag_id
    guard = FrontRearGuard(config.anchors[1], a, config.target.tag_id)
    assert guard.measurement(frame, a) == (distance, 10)


def test_runtime_preview_and_geometry_agree_beyond_old_eight_metre_gate():
    runtime = build_runtime(unlimited_config())
    try:
        runtime.feed_bytes('A', location_bytes(distance_cm=1200, azimuth_deg=0, elevation_deg=0))
        snap = runtime.tick()
        data = runtime.payload(snap)['anchors']['A']
        assert snap.target.valid
        assert data['reference_adjusted']['range_valid'] is True
    finally:
        runtime.close()


@pytest.mark.parametrize('distance', [4.01, 12., 100.])
def test_far_side_rear_and_turn_forward_do_not_have_hidden_caps(distance):
    c = context(100., 40., distance)
    assert SideSearch.geometry(100., c)
    assert RearTurn.geometry(c)
    assert turn_forward_fraction(100., .5, None, c, 100.) == .1
    f = controller()
    outputs = [step(f, 100.+i*.05, 0., distance) for i in range(1, 51)]
    assert max(outputs) > 0. and max(outputs) <= .9


def test_front_only_continuity_still_expires_for_far_target():
    continuity = TrackingContinuity()
    c = context(100., 0., 12.)
    frames = {'B': anchor(12.)}
    continuity.apply(100., True, None, None, c, 0., 12., 0., frames)
    reason, result = continuity.apply(100.1, True, None, 'test_front_rear_unavailable',
                                     c, 0., 12., 0., frames)
    assert reason is None and result['degraded']
    reason, result = continuity.apply(101.2, True, None, 'test_front_rear_unavailable',
                                     c, 0., 12., 0., frames)
    assert reason == 'test_front_rear_unavailable' and not result.get('degraded')


@pytest.mark.parametrize('value', [math.nan, math.inf, -math.inf, 0., -.1, .1])
def test_unlimited_range_does_not_admit_nonfinite_or_too_close_values(value):
    assert not unlimited_config().anchors[0].accepts_range(value)


def test_configured_upper_bound_remains_supported_and_validated():
    a = parse_config(config_dict()).anchors[0]
    assert a.accepts_range(8.) and not a.accepts_range(8.01)
    for bad in (True, 'none', -1., math.inf):
        data = config_dict()
        data['anchors']['A']['max_range_m'] = bad
        with pytest.raises(ConfigError):
            parse_config(data)
    data = config_dict()
    del data['anchors']['A']['max_range_m']
    with pytest.raises(ConfigError):
        parse_config(data)


@pytest.mark.parametrize('changes', [
    {'data_age_ms': 301}, {'raw_age_ms': 301}, {'reject_reason': 'jump'},
    {'reader_alive': False}, {'tag_id': 1},
    {'reference_adjusted': {'range_valid': True, 'distance_m': 12.,
                            'azimuth_deg': 180.01, 'elevation_deg': 0.}},
    {'reference_adjusted': {'range_valid': True, 'distance_m': 12.,
                            'azimuth_deg': 0., 'elevation_deg': 60.01}},
])
def test_far_targets_still_require_fresh_valid_id_and_angles(changes):
    f = StraightTest(5435, 5435)
    assert f.target(anchor(12., **changes), 100.)[0] is not None


def test_far_range_jump_near_stop_and_stale_robot_guards_remain():
    f = StraightTest(5435, 5435)
    f.target(anchor(12.), 99.)
    assert f.target(anchor(12.), 100.)[0] is None
    assert f.target(anchor(30.), 100.01)[0] == 'test_range_jump'
    f = controller()
    assert step(f, 100.05, 0., .5) == 0.
    assert f.reason == 'test_distance_stop'
    f = controller()
    assert f.step(100.1, replace(ready(100.1), motion_at=99.), None, 12., True) == 0.
    assert not f.active
