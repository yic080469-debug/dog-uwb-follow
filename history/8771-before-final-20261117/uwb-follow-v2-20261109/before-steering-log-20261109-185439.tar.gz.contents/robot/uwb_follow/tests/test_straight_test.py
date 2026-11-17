import math
import unittest
from dataclasses import replace

from m20_follow.straight_test import StraightTest
from m20_follow.transport import M20Session
from test_native import settings, ready


def anchor(distance=2.5, **changes):
    return {"configured_anchor_id": 5435, "anchor_id": 5435, "tag_id": 5435,
            "reader_alive": True, "reacquire_remaining": 0, "raw_age_ms": 10,
            "data_age_ms": 10, "reference_adjusted": {"range_valid": True,
                "distance_m": distance, "azimuth_deg": 0, "elevation_deg": 0}, **changes}


class StraightTestCase(unittest.TestCase):
    def new_test(self):
        t = StraightTest(5435, 5435)
        t.confirm(99)
        t.target(anchor(), 99)
        self.assertEqual(t.target(anchor(), 100)[0], None)
        self.assertTrue(t.start(100, ready(), t.blockers(100, ready(), None, True))[0])
        return t

    def test_no_motion_until_first_browser_heartbeat_then_ramp_and_hold(self):
        t = self.new_test()
        self.assertEqual(t.step(100.05, ready(100.05), None, 4, True), 0)
        self.assertTrue(t.heartbeat(100.1))
        self.assertAlmostEqual(t.step(100.1, ready(100.1), None, 4, True), .01)
        for i in range(2, 42):
            now = 100+i*.05
            t.heartbeat(now)
            value = t.step(now, ready(now), None, 4, True)
            self.assertGreaterEqual(value, 0)
            self.assertLessEqual(value, .3)
        self.assertAlmostEqual(value, .3)
        self.assertEqual(t.step(102.11, ready(102.11), None, 1.6, True), 0)
        self.assertEqual(t.reason, "test_holding")

    def test_failures_latch_until_explicit_start(self):
        for bad_state, target_reason, allowed, sender_fault in (
                (ready(100.2), "test_tag_unavailable", True, False),
                (replace(ready(100.2), fault_epoch=6), None, True, False),
                (replace(ready(100.2), ooa=0), None, True, False),
                (replace(ready(100.2), vx=.31), None, True, False),
                (ready(100.2), None, False, False),
                (ready(100.2), None, True, True)):
            t = self.new_test()
            t.heartbeat(100.1)
            self.assertEqual(t.step(100.2, bad_state, target_reason, 3, allowed, sender_fault), 0)
            self.assertFalse(t.active)
            self.assertEqual(t.step(100.3, ready(100.3), None, 3, True), 0)
            self.assertFalse(t.heartbeat(100.3))

    def test_deadline_does_not_extend_with_heartbeats_and_no_late_renewal(self):
        t = self.new_test()
        for i in range(1, 40):
            now = 100+i*.25
            self.assertTrue(t.heartbeat(now))
            t.step(now, ready(now), None, 3, True)
        self.assertFalse(t.start(109.9, ready(109.9), [])[0])
        self.assertEqual(t.until, 110)
        self.assertEqual(t.step(110, ready(110), None, 3, True), 0)
        self.assertEqual(t.reason, "test_complete")
        t = self.new_test()
        self.assertFalse(t.heartbeat(100.81))
        self.assertFalse(t.active)

    def test_target_requires_fresh_identity_valid_geometry_and_reacquisition(self):
        for a in (anchor(tag_id=7), anchor(anchor_id=7), anchor(raw_age_ms=301),
                  anchor(data_age_ms=None), anchor(reader_alive=False), anchor(reacquire_remaining=2),
                  anchor(reader_error="io"), anchor(reject_reason="sequence"),
                  anchor(reference_adjusted={"range_valid": False}), anchor(distance=math.nan),
                  anchor(reference_adjusted={"range_valid": True, "distance_m": 3,
                                            "azimuth_deg": 16, "elevation_deg": 0})):
            self.assertIsNotNone(StraightTest(5435, 5435).target(a, 100)[0])
        t = StraightTest(5435, 5435)
        self.assertEqual(t.target(anchor(), 100)[0], "test_target_settling")
        self.assertEqual(t.target(anchor(distance=3.5), 100.1)[0], "test_range_jump")

    def test_transport_independently_limits_axis_and_latches_watchdog(self):
        s = M20Session("unused", 1, settings=settings(straight_test_enabled=True), enabled=False)
        s._state = ready()
        s.set_test_axis(.3, 100, 5, 110, 100)
        self.assertEqual(s.permitted_test_axis(100.1), 0)  # no scene confirmation
        self.assertTrue(s.confirm_test_control(100))
        self.assertEqual(s.permitted_test_axis(100.1), .3)
        self.assertEqual(s.permitted_test_axis(100.21), 0)  # ROS loop stalled
        s.set_test_axis(.3, 100.22, 5, 110, 100.22)
        s._state = ready(100.22)
        self.assertEqual(s.permitted_test_axis(100.23), 0)  # cannot auto recover
        self.assertTrue(s.test_fault)
        s.stop_test(100.3)
        self.assertEqual(s.permitted_test_axis(100.31), 0)
        for x, until in ((.31, 110), (-.1, 110), (.1, 111)):
            with self.assertRaises(ValueError):
                s.set_test_axis(x, 100, 5, until, 100)
        self.assertEqual(s.permitted_velocity(100), (0, 0))  # normal SI gate remains closed

    def test_socket_guard_rechecks_mode_epoch_speed_and_browser_deadline(self):
        for state, now in ((replace(ready(), mode=0), 100.1),
                           (replace(ready(), fault_epoch=6), 100.1),
                           (replace(ready(), vx=.31), 100.1),
                           (ready(), 100.81)):
            s = M20Session("unused", 1, settings=settings(straight_test_enabled=True))
            s.confirm_test_control(100)
            s._state = state
            s.set_test_axis(.3, 100, 5, 110, 100)
            self.assertEqual(s.permitted_test_axis(now), 0)


if __name__ == "__main__":
    unittest.main()
