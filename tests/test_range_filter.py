"""Follow the current front target through isolated range spikes, never stale data."""
import ast
import copy
import math
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from m20_follow.range_filter import FollowRangeFilter
from m20_follow.auto_follow import AutoFollow, stand_target
from m20_follow.straight_test import StraightTest
from m20_follow.tracking_continuity import TrackingContinuity
from test_far_follow_continuity import frame, guard
from test_direction_acquisition import PROFILES
from test_native import ready


def filtered(filt, now, a=4.5, b=4., **changes):
    anchors = {'A': frame(now, a), 'B': {**frame(now, b), **changes}}
    return filt.apply(now, anchors)


def test_single_spike_is_removed_but_sustained_change_reaches_jump_guard():
    filt = FollowRangeFilter({'A': 5435, 'B': 5435}, 5435)
    values = []
    for i, d in enumerate([4., 4., 4., 4.7, 4., 4., 6., 6., 6.]):
        values.append(filtered(filt, 100.+i*.05, b=d)['B']['reference_adjusted']['distance_m'])
    assert values == [4., 4., 4., 4., 4., 4., 4., 6., 6.]


@pytest.mark.parametrize('fault', ['stale', 'wrong_tag', 'wrong_anchor', 'reject', 'reader', 'reacquire', 'invalid_range', 'nan'])
def test_invalid_frames_are_not_replaced_by_previous_filtered_distance(fault):
    filt = FollowRangeFilter({'A': 5435, 'B': 5435}, 5435)
    for i in range(3): filtered(filt, 100.+i*.05)
    b = frame(100.15, 4.)
    if fault == 'stale': b['data_age_ms'] = 301
    if fault == 'wrong_tag': b['tag_id'] = 1
    if fault == 'wrong_anchor': b['anchor_id'] = 1
    if fault == 'reject': b['reject_reason'] = 'jump'
    if fault == 'reader': b['reader_alive'] = False
    if fault == 'reacquire': b['reacquire_remaining'] = 2
    if fault == 'invalid_range': b['reference_adjusted']['range_valid'] = False
    if fault == 'nan': b['reference_adjusted']['distance_m'] = math.nan
    assert filt.sample('B', b, 100.15) is b
    assert 'B' not in filt.history


def test_raw_proximity_bypasses_median_and_reset_never_hides_near_target():
    filt = FollowRangeFilter({'A': 5435, 'B': 5435}, 5435)
    for i in range(3): filtered(filt, 100.+i*.05)
    close = filtered(filt, 100.15, a=.5, b=.3)
    assert close['A']['reference_adjusted']['distance_m'] == .5
    assert close['B']['reference_adjusted']['distance_m'] == .3
    assert not filt.history


def test_replayed_sequence_does_not_supply_three_samples_and_input_stays_raw():
    filt = FollowRangeFilter({'B': 5435}, 5435)
    data = frame(100., 4.)
    original = copy.deepcopy(data)
    for i in range(4):
        data['data_age_ms'] = data['raw_age_ms'] = i*25.
        out = filt.sample('B', data, 100.+i*.025)
        assert out['range_filter']['samples'] == 1
    assert data['reference_adjusted'] == original['reference_adjusted']
    assert 'range_filter' not in data


def test_filter_restarts_after_input_gap():
    filt = FollowRangeFilter({'B': 5435}, 5435)
    for i in range(3): filt.sample('B', frame(100.+i*.05, 4.), 100.+i*.05)
    out = filt.sample('B', frame(100.4, 6.), 100.4)
    assert out['reference_adjusted']['distance_m'] == 6.
    assert out['range_filter']['samples'] == 1


@pytest.mark.parametrize('profile', PROFILES)
@pytest.mark.parametrize('distance', [2., 3., 4., 6.])
def test_periodic_single_front_range_spikes_do_not_stop_far_follow(profile, distance):
    _, mode, gait = profile
    f = StraightTest(5435, 5435); f.follow_mode, f.follow_gait = mode, gait
    g, c, filt = guard(), TrackingContinuity(), FollowRangeFilter({'A': 5435, 'B': 5435}, 5435)
    outputs = []
    for i in range(200):
        now = 100.+i*.05
        # Isolated positive and negative errors twice per second; real person
        # remains at the same forward range.
        raw = distance+(.65 if i % 20 == 5 else -.6 if i % 20 == 15 else 0.)
        aa = filtered(filt, now, a=distance+.5, b=raw)
        b_reason, d = f.target(aa['B'], now)
        dr = g.update(aa['B'], aa['A'], now)
        context = {**g.detail, 'pair_at': now, 'B_azimuth_deg': 0., 'B_elevation_deg': 0.}
        reason, context = c.apply(now, f.active, b_reason, dr, context, f.bearing_deg, d, 0., aa)
        state = replace(ready(now), mode=mode, gait=gait, yaw=0.)
        f.direction_context = context
        if i == 20:
            f.confirm(now)
            assert f.start(now, state, f.blockers(now, state, reason, True))[0]
        f.step(now, state, reason, d, True)
        if i > 35: outputs.append(f.fraction)
    assert min(outputs) >= .45
    # A sustained true step remains a jump, rather than being smoothed away.
    for j in range(2):
        now = 110.+j*.05
        aa = filtered(filt, now, a=distance+.5, b=distance+2.)
        b_reason, d = f.target(aa['B'], now)
        dr = g.update(aa['B'], aa['A'], now)
    assert b_reason is not None or dr is not None


def test_node_uses_conditioned_data_for_target_direction_continuity_and_log(tmp_path):
    # Execute the real tick up to state/telemetry wiring without importing ROS.
    p = Path(__file__).parents[1]/'m20_follow/ros_node.py'
    cls = next(n for n in ast.parse(p.read_text(encoding='utf-8')).body if isinstance(n, ast.ClassDef))
    tick = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'tick')
    cutoff = next(i for i, n in enumerate(tick.body) if isinstance(n, ast.Assign)
                  and isinstance(n.targets[0], ast.Attribute) and n.targets[0].attr == 'proposal')
    tick.body = tick.body[:cutoff]
    scope = {"stand_target": stand_target}
    exec(compile(ast.fix_missing_locations(ast.Module(body=[tick], type_ignores=[])), str(p), 'exec'), scope)
    node = SimpleNamespace(runtime=Mock(), straight=Mock(), front_rear=Mock(), session=Mock(), continuity=Mock())
    node.auto = AutoFollow({'enabled':True,'exclusive_control':True}, tmp_path/'stop.json')
    node.config = SimpleNamespace(anchors=[SimpleNamespace(name=n,anchor_id=5435) for n in ('A','B')],
                                  target=SimpleNamespace(tag_id=5435))
    raw = {'A': {**frame(100., 4.5), 'distance_m':4.5},
           'B': {**frame(100., 4.), 'distance_m':4.33}}
    conditioned = {**raw, 'B': frame(100., 3.)}
    node.runtime.tick.return_value = SimpleNamespace(now=100.)
    node.runtime.payload.return_value = {'anchors': raw}
    node.range_filter = Mock(); node.range_filter.apply.return_value = conditioned
    node.straight.target.return_value = (None, 3.)
    node.straight.bearing_deg = 0.; node.straight.active = True
    node.straight.rear_turn.detail = node.straight.side_search.detail = None
    node.front_rear.update.return_value = None
    node.front_rear.detail = {'phase': 'front'}; node.front_rear.paired_inputs = None
    node.continuity.apply.return_value = (None, {})
    scope['tick'](node)
    node.straight.target.assert_called_once_with(conditioned['B'], 100.)
    node.front_rear.update.assert_called_once_with(conditioned['B'], conditioned['A'], 100.)
    assert node.continuity.apply.call_args.args[-1] is conditioned
    assert node.auto.stand_input['ready']
    assert node.auto.stand_input['raw_distance_m']['B'] == raw['B']['distance_m']
