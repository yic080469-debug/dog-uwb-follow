import math
import unittest
from dataclasses import replace
import test_straight_test
from test_native import ready
from m20_follow.rear_turn import RearTurn


def context(now, phase="rear", **changes):
    return {"phase": phase, "A_distance_m": 2., "B_distance_m": 2.8,
            "A_azimuth_deg": 0., "A_elevation_deg": 0.,
            "B_azimuth_deg": 0., "B_elevation_deg": 0., "pair_at": now, **changes}


class RearTurnTest(unittest.TestCase):
    def turning(self, az=0, yaw=0):
        t = RearTurn()
        for now in (100, 100.3, 100.7):
            result = t.step(now, yaw, context(now, A_azimuth_deg=az), "test_target_behind")
        self.assertEqual(result[1], -.9 if az > 0 else .9)
        return t

    def test_measures_half_turn_across_wrap_and_waits_for_front(self):
        t = self.turning(yaw=3.)
        for i in range(1, 32):
            yaw = (3.+i*.1+math.pi) % (2*math.pi)-math.pi
            result = t.step(100.7+i*.1, yaw, context(100.7+i*.1), "test_target_behind")
        self.assertEqual(result[1], 0)
        self.assertEqual(t.detail["phase"], "await_front")
        self.assertGreaterEqual(t.detail["progress_deg"], 177)
        for i in range(3):
            self.assertEqual(t.step(104+i, yaw, context(104+i), "test_target_behind")[1], 0)
        for now in (108, 108.3, 108.7, 108.8, 108.9, 109., 109.1, 109.2, 109.3):
            result = t.step(now, yaw, context(now, "front"), None)
        self.assertEqual(result[2], "test_rear_turn_complete")
        self.assertEqual(t.detail["phase"], "complete")

    def test_right_half_turn_uses_negative_heading(self):
        t = self.turning(az=20)
        for i in range(1, 32):
            result = t.step(100.7+i*.1, -i*.1, context(100.7+i*.1), "test_target_behind")
        self.assertEqual(result[1], 0)
        self.assertEqual(t.detail["phase"], "await_front")

    def test_pause_preserves_progress_and_requires_stable_recovery(self):
        t = self.turning()
        t.step(100.8, .2, context(100.8), "test_target_behind")
        r = t.step(100.9, .3, context(100.9, "unavailable"), "test_front_rear_unavailable")
        self.assertEqual(r[1], 0)
        self.assertAlmostEqual(t.progress, .3)
        self.assertEqual(t.step(101, .3, context(101), "test_target_behind")[1], 0)
        self.assertEqual(t.step(101.3, .3, context(101.3), "test_target_behind")[1], 0)
        self.assertEqual(t.step(101.7, .3, context(101.7), "test_target_behind")[1], .9)
        self.assertAlmostEqual(t.progress, .3)

    def test_heading_missing_jump_wrong_direction_and_stall_latch(self):
        for heading, reason in [(None, "test_heading_invalid"), (2., "test_heading_jump"),
                                (-.3, "test_rear_turn_wrong_direction")]:
            t = self.turning()
            r = t.step(100.8, heading, context(100.8), "test_target_behind")
            self.assertEqual(r[1:], (0., reason, True))
        t = self.turning()
        self.assertEqual(t.step(104, 0, context(104), "test_target_behind")[2:],
                         ("test_rear_turn_stalled", True))

    def test_proximity_rear_settling_and_robot_fault_still_zero(self):
        t = test_straight_test.StraightTestCase().new_test()
        t.direction_context = context(100)
        t.bearing_deg = 0
        t.step(100.05, replace(ready(100.05), yaw=0), "test_target_behind", 2.8, True)
        self.assertEqual(t.yaw_fraction, 0)
        for now in (100.1, 100.4, 100.8):
            t.heartbeat(now)
            t.direction_context = context(now)
            t.step(now, replace(ready(now), yaw=0), "test_target_behind", 2.8, True)
        self.assertEqual((t.fraction, t.yaw_fraction), (0, .9))
        t.direction_context = context(100.9, A_distance_m=.5)
        t.step(100.9, replace(ready(100.9), yaw=.1), "test_target_behind", 2.8, True)
        self.assertEqual((t.fraction, t.yaw_fraction), (0, 0))
        t.direction_context = context(101)
        t.step(101, replace(ready(101), yaw=.1, hes=1), "test_target_behind", 2.8, True)
        self.assertFalse(t.active)
        self.assertEqual((t.fraction, t.yaw_fraction), (0, 0))
        self.assertIsNone(t.rear_turn.detail)

    def test_repeated_target_pair_never_starts_and_bad_rear_angles_wait(self):
        t = RearTurn()
        for now in (100, 100.3, 100.7, 101):
            self.assertEqual(t.step(now, 0, context(100), "test_target_behind")[1], 0)
        for az, el in [(float("nan"),0), (0,61), (91,0)]:
            self.assertEqual(RearTurn().step(100,0,context(100,A_azimuth_deg=az,
                A_elevation_deg=el), "test_target_behind")[2], "test_rear_geometry_invalid")

    def test_front_zero_at_98_degrees_cannot_end_half_turn(self):
        # Regression for the field log: front capture completed at ~98 degrees.
        for direction in (1, -1):
            t = self.turning(az=20 if direction < 0 else 0)
            for i, degrees in enumerate((40, 80, 98, 98, 98, 120, 149.9, 150.1, 160, 176.9)):
                now = 100.8+i*.2
                result = t.step(now, direction*math.radians(degrees),
                                context(now, "front", B_azimuth_deg=0), None)
                self.assertEqual(result[1:], ((.9 if degrees < 150 else .7)*direction, "test_rear_turning", False))
                self.assertFalse(t.alignment)
            now += .2
            result = t.step(now, direction*math.radians(177.1),
                            context(now, "front", B_azimuth_deg=-15*direction), None)
            self.assertEqual(result[1], 0)
            for delay in (.05, .1):
                result = t.step(now+delay, direction*math.radians(177.1),
                                context(now+delay, "front", B_azimuth_deg=-15*direction), None)
            self.assertEqual(result[1], -.5*direction)
            self.assertEqual(t.detail["completion_basis"], "heading_limit")
            for delay in (.15, .25, .35, .45, .55, .65):
                result = t.step(now+delay, direction*math.radians(176),
                                context(now+delay, "front", B_azimuth_deg=3), None)
                self.assertEqual(result[1], 0)
            self.assertEqual(result[2], "test_rear_turn_complete")

    def test_single_or_stale_front_frame_does_not_finish_turn(self):
        t = self.turning()
        t.step(100.8, 1., context(100.8), "test_target_behind")
        for now in (101, 101.1, 101.2):
            t.step(now, 1.2, context(101, "front"), None)
        self.assertFalse(t.alignment)
        self.assertEqual(t.step(101.4, 1.2, context(101, "front"), None)[1], 0)
        self.assertFalse(t.alignment)
        self.assertEqual(t.detail["phase"], "paused")

    def test_aligned_single_frame_does_not_release_and_loss_pauses(self):
        t = self.turning()
        for i in range(1, 32):
            t.step(100.7+i*.1, i*.1, context(100.7+i*.1), "test_target_behind")
        for now in (104, 104.3, 104.7, 104.72, 104.74):
            result = t.step(now, 3.1, context(now, "front", B_azimuth_deg=20), None)
        self.assertEqual(result[1], .5)
        self.assertEqual(t.step(104.8, 3.2, context(104.8, "front"), None)[1], 0)
        result = t.step(105, 3.2, context(105, "unavailable"), "test_front_rear_unavailable")
        self.assertEqual(result[1], 0)
        self.assertIsNotNone(t.detail)
        for now in (105.1, 105.3):
            self.assertEqual(t.step(now, 3.2, context(now, "front"), None)[1], 0)
        self.assertIsNotNone(t.detail)

    def test_alignment_has_travel_budget_and_stall_guard(self):
        for stalled in (False, True):
            t = self.turning()
            for i in range(1, 32):
                t.step(100.7+i*.1, i*.1, context(100.7+i*.1), "test_target_behind")
            for now in (104, 104.3, 104.7, 104.72, 104.74):
                t.step(now, 3.1, context(now, "front", B_azimuth_deg=20), None)
            if stalled:
                for i in range(1, 35):
                    now = 104.74+i*.1
                    result = t.step(now, 3.1, context(now, "front", B_azimuth_deg=20), None)
                    if result[3]:
                        break
                self.assertEqual(result[2:], ("test_rear_turn_stalled", True))
            else:
                for i in range(1, 18):
                    result = t.step(104.7+i*.1, 3.1+i*.1,
                                    context(104.7+i*.1, "front", B_azimuth_deg=20), None)
                self.assertEqual(result[2:], ("test_rear_alignment_limit", True))

    def test_stopped_turn_diagnostic_survives_zero_and_clears_on_prepare(self):
        t = test_straight_test.StraightTestCase().new_test()
        t.rear_turn = self.turning()
        t.stop("test_rear_turn_stalled")
        self.assertIsNone(t.rear_turn.detail)
        self.assertEqual(t.last_rear_turn["stop_reason"], "test_rear_turn_stalled")
        self.assertEqual((t.fraction, t.yaw_fraction), (0, 0))
        t.confirm(102)
        self.assertIsNone(t.last_rear_turn)

    def aligning(self):
        t = self.turning()
        for i in range(1, 32):
            t.step(100.7+i*.1, i*.1, context(100.7+i*.1), "test_target_behind")
        for now in (104, 104.3, 104.7, 104.75, 104.8):
            t.step(now, 3.1, context(now, "front", B_azimuth_deg=-20), None)
        return t

    def test_small_angle_jitter_completes_without_restarting_turn(self):
        t = self.aligning()
        # Includes >5 degree samples which used to reset the completion window.
        for i, angle in enumerate((-4, -1, -4, 1, -2, -6, -9, 7, -8, 6, 4)):
            now = 104.85+i*.05
            r = t.step(now, 3.1, context(now, "front", B_azimuth_deg=angle), None)
            self.assertEqual(r[1], 0)
            if r[2] == "test_rear_turn_complete":
                break
        self.assertEqual(r[2], "test_rear_turn_complete")

    def test_large_departure_or_target_loss_cancels_alignment_hold(self):
        for loss in (False, True):
            t = self.aligning()
            for i in range(4):
                now = 104.85+i*.05
                t.step(now, 3.1, context(now, "front", B_azimuth_deg=1), None)
            r = t.step(105.05, 3.1,
                       context(105.05, "unavailable" if loss else "front", B_azimuth_deg=30),
                       "test_front_rear_unavailable" if loss else None)
            self.assertNotEqual(r[2], "test_rear_turn_complete")
            self.assertFalse(t.aligned_hold)

    def test_single_opposite_spike_never_reverses_turn(self):
        t = self.aligning()
        self.assertEqual(t.step(104.85, 3.1, context(104.85, "front", B_azimuth_deg=45), None)[1], 0)
        for now in (104.9, 104.95):
            self.assertEqual(t.step(now, 3.1, context(now, "front", B_azimuth_deg=-20), None)[1], 0)
        self.assertEqual(t.step(105, 3.1, context(105, "front", B_azimuth_deg=-20), None)[1], -.5)

    def test_controller_releases_after_jitter_and_keeps_completion_evidence(self):
        t = test_straight_test.StraightTestCase().new_test()
        t.rear_turn = self.aligning()
        for i, angle in enumerate((-4, -1, -4, 1, -2, -6, -9, 7, -8, 6, 4)):
            now = 104.85+i*.05
            # Keep a live lease while exercising the existing active controller.
            t.heartbeat_at = now
            t.heartbeat_seen = True
            t.direction_context = context(now, "front", B_azimuth_deg=angle)
            t.bearing_deg = angle
            t.step(now, replace(ready(now), yaw=3.1), None, 2.8, True)
            self.assertEqual(t.fraction, 0)
            if t.reason == "test_rear_turn_complete":
                break
        self.assertIsNone(t.rear_turn.detail)
        self.assertEqual(t.last_rear_turn["stop_reason"], "test_rear_turn_complete")
        now += .05
        t.heartbeat(now)
        t.direction_context = context(now, "front")
        t.bearing_deg = 0
        t.step(now, replace(ready(now), yaw=3.1), None, 2.8, True)
        self.assertGreater(t.fraction, 0)


if __name__ == "__main__":
    unittest.main()
