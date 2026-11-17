import math
import unittest
from dataclasses import replace

from m20_follow.approach_turn import ApproachTurn, turn_plan
from test_native import ready
import test_straight_test


class ApproachTurnTest(unittest.TestCase):
    def test_reference_min_max_and_timing(self):
        for angle in (-90, -30, -6, 6, 30, 90):
            p = turn_plan(angle)
            rad = min(.6, max(.2618, abs(math.radians(angle))))
            self.assertAlmostEqual(p["duration_s"], rad*1.6/1.1)
            self.assertEqual(p["yaw_fraction"], math.copysign(.5, angle))

    def test_turning_then_zero_waits_for_actual_stationary_feedback(self):
        t = ApproachTurn()
        self.assertEqual(t.step(100, 90, ready(100)), (True, .5))
        end = t.detail["until"]
        self.assertEqual(t.step(end, -90, ready(end)), (True, 0))
        moving = replace(ready(end+2), wz=.4, stationary_since=None)
        self.assertEqual(t.step(end+2, -90, moving), (True, 0))
        self.assertEqual(t.step(end+2.1, -90,
                         replace(ready(end+2.1), stationary_since=end+2)), (True, 0))
        self.assertEqual(t.step(end+2.61, -90,
                         replace(ready(end+2.61), stationary_since=end+2)), (True, -.5))

    def test_reference_actions_have_zero_intervals_even_with_constant_bearing(self):
        t = ApproachTurn()
        outputs = [t.step(100+i*.05, 90, ready(100+i*.05))[1] for i in range(100)]
        groups = []
        for value in outputs:
            if not groups or groups[-1][0] != value:
                groups.append([value, 1])
            else:
                groups[-1][1] += 1
        self.assertGreaterEqual(len(groups), 6)
        self.assertTrue(all(count <= 18 for value, count in groups if value))
        self.assertTrue(all(count >= 12 for value, count in groups[:-1] if not value))

    def test_loss_stop_and_fault_abort_segment_without_resuming_old_plan(self):
        fixture = test_straight_test.StraightTestCase()
        for cause in ("lost", "mode", "browser", "operator"):
            t = fixture.new_test()
            t.heartbeat(100.1)
            t.bearing_deg = 90
            t.step(100.1, ready(100.1), None, 3, True)
            self.assertIsNotNone(t.turn.detail)
            if cause == "operator":
                t.stop()
            else:
                now = 101 if cause == "browser" else 100.2
                state = replace(ready(now), mode=0) if cause == "mode" else ready(now)
                t.step(now, state, "test_tag_unavailable" if cause == "lost" else None,
                       3, True)
            self.assertIsNone(t.turn.detail)
            self.assertEqual((t.fraction, t.yaw_fraction), (0, 0))


if __name__ == "__main__":
    unittest.main()
