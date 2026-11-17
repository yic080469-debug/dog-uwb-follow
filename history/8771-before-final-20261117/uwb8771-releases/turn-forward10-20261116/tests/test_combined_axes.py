"""Controller-to-sender regression, with no sockets or robot motion."""
import json
import math
from dataclasses import replace

import pytest

from m20_follow.approach_turn import turn_plan
from m20_follow.straight_test import StraightTest, TEST_MAX_YAW_FRACTION
from m20_follow.adaptive_forward import MAX_FORWARD_FRACTION
from m20_follow.transport import AXIS, M20Session, encode
from test_native import ready, settings


def session(now=100.):
    s = M20Session('unused', 1, settings=settings(straight_test_enabled=True))
    s._state = ready(now)
    assert s.confirm_test_control(now)
    assert s.start_test_control(now, None)
    return s


@pytest.mark.parametrize('x,yaw', [
    (.45, .55), (.45, -.55), (.9, .6), (.9, -.6),
    (MAX_FORWARD_FRACTION, TEST_MAX_YAW_FRACTION),
    (MAX_FORWARD_FRACTION, -TEST_MAX_YAW_FRACTION),
])
def test_both_axes_reach_the_wire_contract(x, yaw):
    s = session()
    s.set_test_axis(x, 100., 5, None, yaw=yaw)
    assert s.permitted_test_axes(100.01) == (x, yaw)
    frame = encode(*AXIS, {'X': x, 'Y': 0., 'Z': 0., 'Roll': 0., 'Pitch': 0., 'Yaw': yaw})
    items = json.loads(frame[16:])['PatrolDevice']['Items']
    assert (items['X'], items['Yaw']) == (x, yaw)


@pytest.mark.parametrize('bearing', [-45., -30., 30., 45.])
def test_actual_follow_controller_output_is_accepted_throughout_turn(bearing):
    s = session()
    follow = StraightTest(5435, 5435)
    assert follow.start(100., ready(), [])[0]
    combined = []
    for i in range(1, 31):
        now = 100. + i * .05
        state = ready(now)
        follow.bearing_deg = bearing
        follow.elevation_deg = 0.
        follow.target_sample_at = now
        x = follow.step(now, state, None, 3., True)
        s._state = state
        s.set_test_axis(x, now, follow.epoch, follow.until, yaw=follow.yaw_fraction)
        assert s.permitted_test_axes(now+.01) == (x, follow.yaw_fraction)
        if x > 0. and abs(follow.yaw_fraction) > .5:
            combined.append((x, follow.yaw_fraction))
    assert combined
    assert abs(turn_plan(bearing)['yaw_fraction']) > .5


@pytest.mark.parametrize('x,yaw', [
    (-.01, .6), (.901, .6), (.45, .901), (.45, -.901),
    (math.nan, .6), (.45, math.inf), (.45, math.nan),
])
def test_axis_bounds_and_nonfinite_values_still_rejected(x, yaw):
    with pytest.raises(ValueError):
        session().set_test_axis(x, 100., 5, None, yaw=yaw)


@pytest.mark.parametrize('fault', ['watchdog', 'mode', 'epoch', 'emergency', 'stale'])
def test_combined_output_stops_for_existing_guards(fault):
    s = session()
    s.set_test_axis(.45, 100., 5, None, yaw=.6)
    now = 100.01
    if fault == 'watchdog': now = 100.21
    if fault == 'mode': s._state = replace(s._state, mode=0)
    if fault == 'epoch': s._state = replace(s._state, fault_epoch=6)
    if fault == 'emergency': s._state = replace(s._state, hes=1)
    if fault == 'stale': s._state = replace(s._state, motion_at=99.)
    assert s.permitted_test_axes(now) == (0., 0.)
    assert s.test_fault


def test_explicit_stop_zeros_both_axes():
    s = session()
    s.set_test_axis(.45, 100., 5, None, yaw=.6)
    s.stop_test(100.01)
    assert s.permitted_test_axes(100.02) == (0., 0.)
