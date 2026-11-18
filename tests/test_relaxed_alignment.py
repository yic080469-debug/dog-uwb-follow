"""Small bearing fluctuations must not prevent following a valid 2-4m target."""
import math

import pytest

from m20_follow.side_search import SideSearch
from m20_follow.straight_test import StraightTest
from test_direction_acquisition import PROFILES, context, sample


@pytest.mark.parametrize('profile', PROFILES)
@pytest.mark.parametrize('distance', [2., 3., 4., 5.])
@pytest.mark.parametrize('sign', [-1., 1.])
@pytest.mark.parametrize('search_started', [False, True])
def test_small_fluctuating_angle_releases_follow_at_and_beyond_four_metres(profile, distance, sign, search_started):
    _, mode, gait = profile
    f = StraightTest(5435, 5435); f.follow_mode, f.follow_gait = mode, gait
    for i in range(8):
        state, reason = sample(f, 100.+i*.1, sign*90., 'ambiguous', distance=distance)
    f.confirm(100.7)
    assert f.start(100.7, state, f.blockers(100.7, state, reason, True))[0]
    if search_started:
        for i in range(1, 6):
            sample(f, 100.7+i*.1, sign*90., 'ambiguous', yaw=sign*.01*i, distance=distance)
        assert f.yaw_fraction*sign > 0.
    now = 101.3
    for i in range(30):
        bearing = sign*(9., 14., 18., 12.)[i % 4]
        sample(f, now+i*.05, bearing, yaw=sign*.08, distance=distance)
        if i < 2:
            assert f.fraction == 0.
    assert f.last_side_search['stop_reason'] == 'test_side_search_complete'
    assert not f.align_before_forward
    assert f.fraction >= .45
    assert f.yaw_fraction*sign > 0.  # normal steering continues while advancing


@pytest.mark.parametrize('mode', ['replay', 'stale', 'near', 'rear', 'invalid', 'outside'])
def test_relaxed_alignment_still_needs_fresh_front_clearance(mode):
    s = SideSearch()
    for i in range(8):
        now = 100.+i*.05
        c = context(now, 15.)
        if mode == 'replay': c['pair_at'] = 100.
        if mode == 'stale': c['pair_at'] = now-.31
        if mode == 'near': c['B_distance_m'] = .5
        if mode == 'rear': c['phase'] = 'rear'
        if mode == 'invalid': c['B_azimuth_deg'] = math.nan
        if mode == 'outside': c['B_azimuth_deg'] = 21.
        assert s.step(now, 0., c, None, align_required=True)[2] != 'test_side_search_complete'


def test_single_outside_angle_restarts_confirmation():
    s = SideSearch()
    for now, az in [(100., 15.), (100.1, 15.), (100.14, 21.), (100.2, 15.), (100.3, 15.)]:
        assert s.step(now, 0., context(now, az), None, align_required=True)[2] != 'test_side_search_complete'
    assert s.step(100.4, 0., context(100.4, 15.), None, align_required=True)[2] == 'test_side_search_complete'
