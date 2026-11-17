import math
import unittest
from dataclasses import replace
import test_straight_test
from test_native import ready
from m20_follow.rear_turn import RearTurn


def context(now, phase="rear", **changes):
    return {"phase": phase, "A_distance_m": 2., "B_distance_m": 2.8,
            "A_azimuth_deg": 0., "A_elevation_deg": 0., "pair_at": now, **changes}


class RearTurnTest(unittest.TestCase):
    def turning(self, az=0, yaw=0):
        t = RearTurn()
        for now in (100, 100.3, 100.7):
            result = t.step(now, yaw, context(now, A_azimuth_deg=az), "test_target_behind")
        self.assertEqual(result[1], -.5 if az > 0 else .5)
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
        self.assertEqual(t.step(108, yaw, context(108, "front"), None)[2], "test_rear_turn_complete")
        self.assertIsNone(t.detail)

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
        self.assertEqual(t.step(101.7, .3, context(101.7), "test_target_behind")[1], .5)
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

    def test_proximity_and_first_heartbeat_robot_fault_still_zero(self):
        t = test_straight_test.StraightTestCase().new_test()
        t.direction_context = context(100)
        t.bearing_deg = 0
        t.step(100.05, replace(ready(100.05), yaw=0), "test_target_behind", 2.8, True)
        self.assertEqual(t.yaw_fraction, 0)
        for now in (100.1, 100.4, 100.8):
            t.heartbeat(now)
            t.direction_context = context(now)
            t.step(now, replace(ready(now), yaw=0), "test_target_behind", 2.8, True)
        self.assertEqual((t.fraction, t.yaw_fraction), (0, .5))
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


if __name__ == "__main__":
    unittest.main()
