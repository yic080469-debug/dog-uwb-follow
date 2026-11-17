import math
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from m20_follow.tracking_continuity import TrackingContinuity
from m20_follow.front_rear import FrontRearGuard
from m20_follow.side_search import SideSearch
from m20_follow.straight_test import StraightTest
from test_native import ready


def anchor(key="B", at=100., distance=2., az=0., age=10.):
    identity = 5435 if key == "B" else 5436
    return dict(configured_anchor_id=identity, anchor_id=identity, tag_id=5435,
        sequence_id=int(at*100), reader_alive=True, reader_error=None, reject_reason=None,
        reacquire_remaining=0, raw_age_ms=age, data_age_ms=age,
        reference_adjusted=dict(range_valid=True, distance_m=distance, azimuth_deg=az, elevation_deg=0.))


class ContinuityTest(unittest.TestCase):
    def setUp(self):
        self.c = TrackingContinuity()

    def update(self, now, reason=None, phase="front", b_reason=None, active=True,
               bearing=0., distance=2., yaw=0., rear_distance=3., b_age=10):
        context = dict(phase=phase, A_distance_m=rear_distance, B_distance_m=distance)
        return self.c.apply(now, active, b_reason, reason, context, bearing, distance, yaw,
                            {"B": anchor(at=now, distance=distance, az=bearing, age=b_age)})

    def test_dual_confidence_allows_bounded_fresh_front_only(self):
        self.update(100)
        reason, c = self.update(100.1, "test_front_rear_unavailable", "unavailable", rear_distance=None)
        self.assertIsNone(reason)
        self.assertTrue(c["degraded"])
        self.assertEqual(c["phase"], "front_single")
        for i in range(2,20):
            self.assertIsNone(self.update(100+i*.05, "test_front_rear_unavailable", rear_distance=None)[0])
        # One-station frames cannot renew dual-station confidence.
        self.assertEqual(self.update(101.01, "test_front_rear_unavailable", rear_distance=None)[0],
                         "test_front_rear_unavailable")

    def test_single_station_cannot_start_or_establish_trust(self):
        for i in range(20):
            r, _ = self.update(100+i*.05, "test_front_rear_unavailable", active=False, rear_distance=None)
            self.assertEqual(r, "test_front_rear_unavailable")

    def test_no_forward_degrade_with_stale_invalid_near_or_lateral_front(self):
        cases = [dict(b_age=501), dict(b_reason="test_tag_unavailable"), dict(distance=.4),
                 dict(bearing=50), dict(yaw=math.radians(20)), dict(rear_distance=.4),
                 dict(distance=3.8)]
        for changes in cases:
            with self.subTest(changes=changes):
                self.c = TrackingContinuity(); self.update(100)
                r, ctx = self.update(100.1, "test_front_rear_unavailable", **changes)
                self.assertIsNotNone(r)
                self.assertFalse(ctx.get("degraded", False))

    def test_rear_ambiguous_or_jump_evidence_revokes_confidence(self):
        for reason in ("test_target_behind", "test_front_rear_ambiguous", "test_front_rear_range_jump"):
            self.c = TrackingContinuity(); self.update(100)
            self.assertEqual(self.update(100.05, reason)[0], reason)
            self.assertIsNotNone(self.update(100.1, "test_front_rear_unavailable")[0])

    def test_diagnostics_keep_raw_reason_and_anchor_age(self):
        self.update(100)
        self.update(100.05, "test_front_rear_unavailable", rear_distance=None)
        self.assertEqual(self.c.detail["raw_reason"], "test_front_rear_unavailable")
        self.assertIsNone(self.c.detail["effective_reason"])
        self.assertEqual(self.c.detail["anchors"]["B"]["data_age_ms"], 10)


class PairTest(unittest.TestCase):
    def setUp(self):
        cfg = lambda identity: SimpleNamespace(anchor_id=identity, min_range_m=.2, max_range_m=8.)
        self.g = FrontRearGuard(cfg(5435), cfg(5436), 5435)

    def test_delayed_stream_pairs_real_history(self):
        self.g.update(anchor(at=100, age=0), anchor("A", at=100, distance=3, age=0), 100)
        self.g.update(anchor(at=100.2, age=0), anchor("A", at=100, distance=3, age=200), 100.2)
        self.assertTrue(self.g.detail["buffer_paired"])
        b, a = self.g.paired_inputs
        self.assertEqual(b["sequence_id"], 10000)
        self.assertAlmostEqual(b["data_age_ms"], 200)

    def test_expired_or_nonexistent_history_does_not_pair(self):
        self.g.update(anchor(at=100.2, age=0), anchor("A", at=100, distance=3, age=200), 100.2)
        self.assertIsNone(self.g.paired_inputs)
        self.g.update(anchor(at=101, age=0), anchor("A", at=100, distance=3, age=1000), 101)
        self.assertIsNone(self.g.paired_inputs)

    def test_close_target_never_hidden_by_old_pair(self):
        self.g.update(anchor(at=100, age=0), anchor("A", at=100, distance=3, age=0), 100)
        self.g.update(anchor(at=100.2, distance=.4, age=0), anchor("A", at=100, distance=3, age=200), 100.2)
        self.assertIsNone(self.g.paired_inputs)

    def test_current_synchronous_rear_evidence_is_not_replaced(self):
        self.g.update(anchor(at=100), anchor("A", at=100, distance=3), 100)
        r = self.g.update(anchor(at=100.1, distance=2.05), anchor("A", at=100.1, distance=1.8), 100.1)
        self.assertIsNone(self.g.paired_inputs)
        self.assertIn(r, ("test_target_behind", "test_front_rear_range_jump"))


class SearchTest(unittest.TestCase):
    def context(self, at, az=40., **changes):
        return dict(phase="front", pair_at=at, A_distance_m=3., B_distance_m=2.,
                    B_azimuth_deg=az, B_elevation_deg=0., **changes)

    def new_search(self):
        s = SideSearch()
        for at in (100, 100.1, 100.21):
            self.assertFalse(s.step(at, 0., self.context(at), None)[0])
        return s

    def lost(self, s, at, yaw=0.):
        c = dict(phase="unavailable", pair_at=None, A_distance_m=None, B_distance_m=None)
        return s.step(at, yaw, c, "test_front_rear_unavailable")

    def test_search_starts_before_sixty_degree_edge_and_x_is_zero(self):
        s = self.new_search()
        handled, yaw, reason, fault = s.step(100.3, 0., self.context(100.3, 50), None)
        self.assertTrue(handled); self.assertEqual(yaw, .5); self.assertFalse(fault)

    def test_recent_direction_allows_one_time_bounded_blind_rotation(self):
        s = self.new_search()
        self.assertEqual(self.lost(s, 100.3)[1], .5)
        self.assertEqual(self.lost(s, 100.6)[1], .5)
        self.assertEqual(self.lost(s, 101.06)[1], 0.)
        for at in (101.1, 101.3, 102): self.assertEqual(self.lost(s, at)[1], 0.)

    def test_blind_search_stops_at_angular_limit_before_timeout(self):
        s = self.new_search(); self.lost(s, 100.3)
        self.assertEqual(self.lost(s, 100.4, math.radians(36))[1], 0.)

    def test_no_history_expired_history_or_proximity_never_blind_rotates(self):
        self.assertEqual(self.lost(SideSearch(), 100.3)[1], 0.)
        self.assertEqual(self.lost(self.new_search(), 101.0)[1], 0.)
        s = self.new_search()
        c = dict(phase="unavailable", pair_at=None, A_distance_m=.4, B_distance_m=None)
        self.assertEqual(s.step(100.3, 0, c, "test_front_rear_unavailable")[1], 0.)

    def test_range_jump_never_authorizes_blind_search(self):
        s = self.new_search(); s.step(100.3, 0, self.context(100.3, 50), None)
        c = dict(phase="range_jump", pair_at=100.4, A_distance_m=3, B_distance_m=2)
        self.assertEqual(s.step(100.4, 0., c, "test_front_rear_range_jump")[1], 0.)

    def test_fresh_capture_and_eight_degree_alignment_finish(self):
        s = self.new_search(); s.step(100.3, 0, self.context(100.3, 50), None)
        for at in (100.4, 100.5, 100.61, 100.72, 100.83, 100.94):
            result = s.step(at, .1, self.context(at, 7), None)
            self.assertEqual(result[1], 0.)
        self.assertEqual(result[2], "test_side_search_complete")

    def test_frozen_alignment_frame_never_finishes(self):
        s=self.new_search();s.step(100.3,0,self.context(100.3,50),None)
        c=self.context(100.4,7)
        for at in (100.4,100.5,100.6):
            self.assertNotEqual(s.step(at,.1,c,None)[2],'test_side_search_complete')

    def test_alignment_bearing_jitter_does_not_latch_wrong_direction(self):
        s = self.new_search()
        s.step(100.3, 0., self.context(100.3, 50), None)
        # This is the observed side-search pattern: the raw bearing crosses
        # the center line and briefly changes sign while the robot settles.
        results = []
        for at, az, yaw in ((100.4, 21., .1), (100.5, -3., .1),
                            (100.61, -21., .1), (100.72, 5., .1),
                            (100.83, 7., .1), (100.94, 6., .1)):
            results.append(s.step(at, yaw, self.context(at, az), None))
        self.assertTrue(all(not result[3] for result in results))
        self.assertNotEqual(results[-1][2], "test_side_wrong_direction")

    def test_overall_search_is_bounded_even_with_valid_ranges(self):
        s=self.new_search();s.step(100.3,0,self.context(100.3,50),None)
        r=s.step(108.31,.1,self.context(108.31,40),None)
        self.assertEqual(r[1],0.);self.assertEqual(r[2],'test_side_search_limit')

    def test_blind_rotation_integrated_controller_never_moves_forward(self):
        from dataclasses import replace
        t=StraightTest(5435,5435);t.active=True;t.epoch=5;t.last_at=100.21;t.fraction=.8
        t.side_search=self.new_search()
        t.direction_context=dict(phase='unavailable',pair_at=None,A_distance_m=None,B_distance_m=None)
        t.step(100.3,replace(ready(100.3),yaw=0.),'test_front_rear_unavailable',None,True)
        self.assertEqual(t.fraction,0.);self.assertEqual(t.yaw_fraction,.5)
        t.step(101.1,replace(ready(101.1),yaw=0.),'test_front_rear_unavailable',None,True)
        self.assertEqual(t.fraction,0.);self.assertEqual(t.yaw_fraction,0.)

    def test_robot_state_fault_still_stops_before_search(self):
        from dataclasses import replace
        t = StraightTest(5435, 5435); t.active=True; t.epoch=5
        t.direction_context=dict(phase="unavailable", pair_at=None)
        t.side_search = self.new_search()
        self.assertEqual(t.step(100.3, replace(ready(100.3), hes=1),
                                "test_front_rear_unavailable", None, True), 0.)
        self.assertEqual(t.yaw_fraction, 0.); self.assertFalse(t.active)


class RecoveryTest(unittest.TestCase):
    def prepared(self):
        t=StraightTest(5435,5435)
        for i in range(15): t.target(anchor(at=100+i*.05),100+i*.05)
        t.active=True; t.epoch=5; t.last_at=100.7
        self.assertIsNotNone(t.trusted_sample)
        return t

    def test_short_front_loss_recovers_on_new_samples_within_point_two_seconds(self):
        t=self.prepared(); self.assertIsNotNone(t.target({},100.75)[0])
        for at in (100.8,100.85,100.9,100.96): r,_=t.target(anchor(at=at),at)
        self.assertIsNone(r)

    def test_long_loss_or_direction_change_requires_full_confirmation(self):
        for delay, az in ((1.,0.),(.1,40.)):
            t=self.prepared();t.target({},100.75)
            for dt in (0,.05,.1,.16):
                at=100.7+delay+dt;r,_=t.target(anchor(at=at,az=az),at)
            self.assertIsNotNone(r)

    def test_identity_change_and_near_range_never_fast_recover(self):
        t=self.prepared(); a=anchor(at=100.8);a['tag_id']=7
        self.assertIsNotNone(t.target(a,100.8)[0]);self.assertIsNone(t.trusted_sample)
        t=self.prepared();r,_=t.target(anchor(at=100.8,distance=.4),100.8)
        self.assertIsNotNone(r)

    def test_single_station_output_never_accelerates_or_restarts(self):
        t=self.prepared();t.bearing_deg=0.;t.target_sample_at=100.75;t.elevation_deg=0.
        t.direction_context=dict(phase="front_single", degraded=True)
        t.forward.step=Mock(return_value=.9)
        for prior in (.7,.3,0.):
            t.fraction=prior;t.last_at=100.7
            value=t.step(100.75,ready(100.75),None,2.,True)
            self.assertLessEqual(value,min(prior,.45))

    def test_any_waiting_target_has_zero_forward_output(self):
        t=self.prepared();t.fraction=.6
        self.assertEqual(t.step(100.75,ready(100.75),'test_tag_unavailable',None,True),0.)
        self.assertEqual(t.yaw_fraction,0.)

    def test_short_pause_preserves_speed_history_without_using_it_for_motion(self):
        t=self.prepared(); t.forward.samples=[(100.69,2.,0.,0.)]
        t.step(100.75,ready(100.75),'test_tag_unavailable',None,True)
        self.assertTrue(t.forward.samples);self.assertEqual(t.fraction,0.)
        t.step(101.1,ready(101.1),'test_tag_unavailable',None,True)
        self.assertFalse(t.forward.samples)


if __name__=='__main__':unittest.main()
