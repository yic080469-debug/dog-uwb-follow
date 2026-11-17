import math
import unittest
from dataclasses import replace
from m20_follow.side_search import SideSearch
from test_rear_turn import context
from test_native import ready
import test_straight_test


class SideSearchTest(unittest.TestCase):
    def known(self, sign=1, yaw=0):
        t = SideSearch()
        for now in (100, 100.15, 100.3):
            self.assertFalse(t.step(now, yaw, context(now, "front", B_azimuth_deg=50*sign), None)[0])
        self.assertIsNotNone(t.history)
        return t

    def searching(self, sign=1, yaw=0):
        t = self.known(sign, yaw)
        result = t.step(100.4, yaw, context(100.4, "ambiguous"), "test_front_rear_ambiguous")
        self.assertEqual(result[1:], (.5*sign, "test_side_searching", False))
        return t

    def test_unknown_old_repeated_and_unstable_direction_never_search(self):
        t = SideSearch()
        self.assertFalse(t.step(100, 0, context(100, "ambiguous"), "test_front_rear_ambiguous")[0])
        t = self.known()
        self.assertFalse(t.step(103, 0, context(103, "ambiguous"), "test_front_rear_ambiguous")[0])
        t = SideSearch()
        for now in (100, 100.1, 100.2):
            t.step(now, 0, context(100, "front", B_azimuth_deg=50), None)
        self.assertIsNone(t.history)
        t = self.known()
        t.step(100.4, 0, context(100.4, "front", B_azimuth_deg=-50), None)
        self.assertFalse(t.step(100.5, 0, context(100.5, "ambiguous"), "test_front_rear_ambiguous")[0])

    def test_edge_starts_in_place_before_ambiguous_range_seam(self):
        for sign in (1, -1):
            for phase in ("front", "front_candidate"):
                t = SideSearch()
                reason = None if phase == "front" else "test_front_rear_settling"
                for now in (100, 100.15, 100.3):
                    r = t.step(now, 0, context(now, phase, B_azimuth_deg=75*sign), reason)
                self.assertEqual(r[1:], (.5*sign, "test_side_searching", False))
                self.assertEqual(t.eligibility["reason"], "side_ready")
                # Angle disappears in the seam, but fresh range and heading retain search.
                r = t.step(100.4, sign*.1, context(100.4, "ambiguous", B_azimuth_deg=None),
                           "test_front_rear_ambiguous")
                self.assertEqual(r[1], .5*sign)

    def test_older_direction_needs_current_agreement_and_expires_at_five_seconds(self):
        for sign in (1, -1):
            for now, az, expected in ((103, 70*sign, True), (103, 0, False),
                                      (103, -70*sign, False), (106, 70*sign, False)):
                t = self.known(sign)
                r = t.step(now, 0, context(now, "ambiguous", B_azimuth_deg=az),
                           "test_front_rear_ambiguous")
                self.assertEqual(r[0], expected)
            t = self.known(sign)
            r = t.step(100.4, 0, context(100.4, "ambiguous", B_azimuth_deg=-70*sign),
                       "test_front_rear_ambiguous")
            self.assertFalse(r[0])
            self.assertEqual(t.eligibility["reason"], "side_direction_conflict")

    def test_edge_search_needs_fresh_stable_valid_ranges_and_angle(self):
        for change in ({"A_distance_m": .5}, {"B_distance_m": .5}, {"A_distance_m": 4.1},
                       {"pair_at": 99}, {"B_elevation_deg": 61}, {"B_azimuth_deg": 86}):
            t = SideSearch()
            for now in (100, 100.15, 100.3):
                c = context(now, "front_candidate", B_azimuth_deg=75)
                c.update(change)
                self.assertFalse(t.step(now, 0, c, "test_front_rear_settling")[0])
        t = self.known()
        self.assertFalse(t.step(100.4, 0, context(100.4, "ambiguous", B_distance_m=.48),
                                "test_front_rear_ambiguous")[0])
        self.assertEqual(t.eligibility["reason"], "side_proximity_stop")

    def test_controller_edge_search_zeroes_forward(self):
        for sign in (1, -1):
            t = test_straight_test.StraightTestCase().new_test()
            for now in (100.05, 100.2, 100.35):
                self.drive(t, now, 0, "front", az=50*sign, reason=None)
            self.assertGreater(t.fraction, 0)
            self.drive(t, 100.45, 0, "front", az=65*sign, reason=None)
            self.assertEqual((t.fraction, t.yaw_fraction), (0, .5*sign))
            self.assertEqual(t.reason, "test_side_searching")

    def test_heading_compensation_does_not_turn_toward_old_side(self):
        t = self.known()
        # Robot already turned 50 degrees: remembered target now ahead.
        self.assertFalse(t.step(100.4, math.radians(50), context(100.4, "ambiguous"),
                                "test_front_rear_ambiguous")[0])

    def test_both_directions_continue_past_90_and_wrap(self):
        for sign in (1, -1):
            t = self.searching(sign, yaw=3*sign)
            for i in range(1, 15):
                yaw = (sign*(3+math.radians(10*i))+math.pi) % (2*math.pi)-math.pi
                now = 100.4+i*.1
                r = t.step(now, yaw, context(now, "ambiguous"), "test_front_rear_ambiguous")
                if i < 9:
                    self.assertEqual(r[1], .5*sign)
            self.assertEqual(r[1:], (.5*sign, "test_side_searching", False))
            self.assertIsNone(t.detail["limit_deg"])
            self.assertGreater(t.detail["travel_deg"], 90)

    def test_completion_depends_on_alignment_before_or_after_ninety(self):
        for sign in (1, -1):
            for degrees in (30, 120):
                t = self.searching(sign)
                for i in range(1, degrees//10+1):
                    now = 100.4+i*.1
                    t.step(now, sign*math.radians(i*10), context(now, "ambiguous"),
                           "test_front_rear_ambiguous")
                yaw = sign*math.radians(degrees)
                for i in range(1, 5):
                    at = now+i*.1
                    r = t.step(at, yaw, context(at, "front", B_azimuth_deg=-15*sign), None)
                self.assertEqual(r[1], -.5*sign)
                for i in range(5, 12):
                    at = now+i*.1
                    r = t.step(at, yaw, context(at, "front", B_azimuth_deg=2), None)
                    self.assertEqual(r[1], 0)
                self.assertEqual(r[2], "test_side_search_complete")
                self.assertEqual(t.detail["completion_basis"], "stable_front_bearing")

    def test_single_aligned_frame_cannot_complete_and_moving_beacon_is_tracked(self):
        t = self.searching()
        self.assertEqual(t.step(100.5, .1, context(100.5, "front"), None)[1], 0)
        self.assertNotEqual(t.detail["phase"], "complete")
        for now in (100.6, 100.8, 101.):
            r = t.step(now, .1, context(now, "front", B_azimuth_deg=30), None)
        self.assertEqual(r[2], "test_side_aligning")
        r = t.step(101.1, .2, context(101.1, "front", B_azimuth_deg=75), None)
        self.assertEqual(r[1:], (.5, "test_side_aligning", False))
        r = t.step(101.2, .3, context(101.2, "unavailable"), "test_front_rear_unavailable")
        self.assertEqual(r[1], 0)

    def test_capture_aligns_before_completion(self):
        for sign in (1, -1):
            t = self.searching(sign)
            for now, angle in ((100.5, .2), (100.65, .3), (100.8, .4)):
                r = t.step(now, sign*angle, context(now, "front", B_azimuth_deg=-15*sign), None)
            self.assertEqual(r[1:], (-.5*sign, "test_side_aligning", False))
            for now in (100.9, 101.1, 101.3):
                r = t.step(now, sign*.35, context(now, "front", B_azimuth_deg=2), None)
                self.assertEqual(r[1], 0)
            self.assertEqual(r[2], "test_side_search_complete")

    def test_stale_near_and_jump_pause_with_stable_recovery(self):
        for c, reason in ((context(100.5, "unavailable"), "test_front_rear_unavailable"),
                          (context(100.5, A_distance_m=.5), "test_target_behind"),
                          (context(100.5, "range_jump"), "test_front_rear_range_jump"),
                          (context(100, "ambiguous"), "test_front_rear_ambiguous")):
            t = self.searching()
            self.assertEqual(t.step(100.5, .1, c, reason)[1], 0)
            self.assertAlmostEqual(t.progress, .1)
            for now in (100.6, 100.9):
                self.assertEqual(t.step(now, .1, context(now, "front", B_azimuth_deg=30), None)[1], 0)
            r = t.step(101.3, .1, context(101.3, "front", B_azimuth_deg=30), None)
            self.assertEqual(r[1], .5)

    def test_faults_and_angle_only_blindness(self):
        for yaw, reason in ((None, "test_heading_invalid"), (2., "test_heading_jump"),
                            (-.3, "test_side_wrong_direction")):
            t = self.searching()
            self.assertEqual(t.step(100.5, yaw, context(100.5, "ambiguous"),
                                    "test_front_rear_ambiguous")[1:], (0., reason, True))
        t = self.searching()
        self.assertEqual(t.step(103.5, 0, context(103.5, "ambiguous"),
                                "test_front_rear_ambiguous")[2:], ("test_side_search_stalled", True))
        t = self.known()
        self.assertEqual(t.step(100.4, 0, context(100.4, "front", B_azimuth_deg=100),
                                "test_target_outside_corridor")[1], .5)
        t = self.known()
        self.assertFalse(t.step(100.4, 0, context(100.4, "front", B_elevation_deg=70),
                                "test_target_outside_corridor")[0])

    def drive(self, t, now, yaw, phase="ambiguous", az=50, reason="test_front_rear_ambiguous", **state):
        t.heartbeat(now)
        t.direction_context = context(now, phase, B_azimuth_deg=az)
        t.bearing_deg = az
        t.step(now, replace(ready(now), yaw=yaw, **state), reason, 2.8, True)

    def test_controller_zero_x_past_90_until_manual_stop(self):
        t = test_straight_test.StraightTestCase().new_test()
        for now in (100.05, 100.2, 100.35):
            self.drive(t, now, 0, "front", reason=None)
        self.drive(t, 100.45, 0)
        self.assertEqual((t.fraction, t.yaw_fraction), (0, .5))
        for i in range(1, 15):
            self.drive(t, 100.45+i*.1, math.radians(i*10))
            self.assertEqual(t.fraction, 0)
        self.assertTrue(t.active)
        self.assertEqual(t.reason, "test_side_searching")
        t.stop()
        self.assertFalse(t.active)
        self.assertEqual(t.last_side_search["stop_reason"], "operator_disarmed")
        self.assertIsNone(t.side_search.detail)
        t.confirm(103)
        self.assertIsNone(t.last_side_search)
        self.assertIsNone(t.side_search.history)

    def test_controller_completion_releases_x_next_tick(self):
        t = test_straight_test.StraightTestCase().new_test()
        t.side_search = self.searching()
        for now in (100.5, 100.65, 100.8, 101., 101.2):
            self.drive(t, now, .2, "front", az=0, reason=None)
            self.assertEqual(t.fraction, 0)
        self.assertEqual(t.reason, "test_side_search_complete")
        self.drive(t, 101.3, .2, "front", az=0, reason=None)
        self.assertGreater(t.fraction, 0)

    def test_rear_priority_and_heartbeat_estop(self):
        t = test_straight_test.StraightTestCase().new_test()
        t.side_search = self.searching()
        self.drive(t, 100.5, .1, "rear", reason="test_target_behind")
        self.assertEqual((t.fraction, t.yaw_fraction), (0, 0))
        self.assertIsNone(t.side_search.detail)
        self.assertEqual(t.last_side_search["stop_reason"], "test_side_target_rear")
        for now in (100.8, 101.2):
            self.drive(t, now, .1, "rear", reason="test_target_behind")
        self.assertIsNotNone(t.rear_turn.detail)
        for fault in ("estop", "manual"):
            t = test_straight_test.StraightTestCase().new_test()
            t.side_search = self.searching()
            self.drive(t, 100.5, .1)
            if fault == "browser":
                t.step(101.5, replace(ready(101.5), yaw=.1), "test_front_rear_ambiguous", 2.8, True)
            elif fault == "estop":
                self.drive(t, 100.6, .1, hes=1)
            else:
                t.stop()
            self.assertFalse(t.active)
            self.assertEqual((t.fraction, t.yaw_fraction), (0, 0))
            self.assertIsNone(t.side_search.detail)


if __name__ == "__main__":
    unittest.main()
