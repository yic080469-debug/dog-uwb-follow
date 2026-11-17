import math
import unittest
from dataclasses import replace

from m20_follow.approach_turn import ApproachTurn, turn_plan
from test_native import ready
import test_straight_test


class ApproachTurnTest(unittest.TestCase):
    def test_fifteen_degree_boundary_and_abort_existing_segment(self):
        for angle in (-15, -10, 0, 10, 15):
            t = ApproachTurn()
            self.assertEqual(t.step(100, angle, ready(100)), (False, 0.))
            t.step(100.1, 30, ready(100.1))
            self.assertIsNotNone(t.detail)
            self.assertEqual(t.step(100.15, angle, ready(100.15)), (False, 0.))
            self.assertIsNone(t.detail)
        for angle in (-15.01, 15.01):
            t = ApproachTurn()
            self.assertEqual(t.step(100, angle, ready(100)), (True, math.copysign(.5, angle)))

    def test_reference_min_max_and_timing(self):
        for angle in (-90, -30, -6, 6, 30, 90):
            p = turn_plan(angle)
            rad = min(.6, max(.2618, abs(math.radians(angle))))
            self.assertAlmostEqual(p["duration_s"], rad*1.6/1.1)
            self.assertEqual(p["yaw_fraction"], math.copysign(.5, angle))

    def test_segment_handoff_has_no_zero_pause_and_ignores_stationarity(self):
        t = ApproachTurn()
        self.assertEqual(t.step(100, 90, ready(100)), (True, .5))
        end = t.detail["until"]
        moving = replace(ready(end), vx=.8, vy=.2, wz=.4, stationary_since=None)
        self.assertEqual(t.step(end, -90, moving), (True, -.5))
        self.assertEqual(t.detail["started_at"], end)
        self.assertEqual(t.step(end+.01, 0, moving), (False, 0))
        self.assertIsNone(t.detail)

    def test_constant_bearing_segments_never_inject_zero(self):
        t = ApproachTurn()
        starts = set()
        for i in range(100):
            now = 100+i*.05
            self.assertEqual(t.step(now, 90, ready(now)), (True, .5))
            starts.add(t.detail["started_at"])
        self.assertGreaterEqual(len(starts), 5)

    def test_loss_stop_and_fault_abort_segment_without_resuming_old_plan(self):
        fixture = test_straight_test.StraightTestCase()
        for cause in ("lost", "mode", "operator"):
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
