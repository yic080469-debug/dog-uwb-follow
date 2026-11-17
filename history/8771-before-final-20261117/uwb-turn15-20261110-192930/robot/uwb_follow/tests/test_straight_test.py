import math
import unittest
from dataclasses import replace
from unittest.mock import Mock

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
        # These regressions isolate turning and fault handling from speed estimation.
        # Real adaptive speed behavior is exercised in test_adaptive_forward and ROS.
        t.forward.step = Mock(return_value=.3)
        return t

    def test_explicit_start_needs_no_browser_heartbeat(self):
        t = self.new_test()
        self.assertGreater(t.step(100.05, ready(100.05), None, 4, True), 0)
        for i in range(2, 42):
            now = 100+i*.05
            value = t.step(now, ready(now), None, 4, True)
            self.assertTrue(t.active)
            self.assertLessEqual(value, .9)
        self.assertAlmostEqual(value, .3)  # synthetic speed request, not the axis limit

    def test_half_meter_stops_both_axes_and_resumes_same_run_above_boundary(self):
        for angle in (-90, -30, 0, 30, 90):
            for distance in (.49, .5):
                with self.subTest(angle=angle, distance=distance):
                    t = self.new_test()
                    t.heartbeat(100.1)
                    t.bearing_deg = angle
                    t.step(100.1, ready(100.1), None, .8, True)
                    self.assertGreater(t.fraction, 0)
                    t.step(100.2, ready(100.2), None, distance, True)
                    self.assertEqual((t.fraction, t.yaw_fraction), (0, 0))
                    self.assertIsNone(t.turn.detail)
                    self.assertEqual(t.reason, "test_distance_stop")
                    self.assertTrue(t.active)
                    t.step(100.3, ready(100.3), None, .51, True)
                    self.assertGreater(t.fraction, 0)
                    self.assertEqual(t.yaw_fraction, math.copysign(.5, angle) if angle else 0)

    def test_failures_latch_until_explicit_start(self):
        for bad_state, target_reason, allowed, sender_fault in (
                (replace(ready(100.2), fault_epoch=6), None, True, False),
                (replace(ready(100.2), ooa=0), None, True, False),
                (replace(ready(100.2), vx=None), None, True, False),
                (ready(100.2), None, False, False),
                (ready(100.2), None, True, True)):
            t = self.new_test()
            t.heartbeat(100.1)
            self.assertEqual(t.step(100.2, bad_state, target_reason, 3, allowed, sender_fault), 0)
            self.assertFalse(t.active)
            self.assertEqual(t.step(100.3, ready(100.3), None, 3, True), 0)
            self.assertFalse(t.heartbeat(100.3))

    def test_continuous_run_survives_old_deadline_without_browser(self):
        t = self.new_test()
        for i in range(1, 14401):
            now = 100+i*.25
            t.step(now, ready(now), None, 3, True)
        self.assertTrue(t.active)
        self.assertIsNone(t.until)
        self.assertIsNone(t.duration)
        self.assertFalse(t.start(now, ready(now), [])[0])
        self.assertTrue(t.heartbeat(now+.81))
        self.assertTrue(t.active)

    def test_late_heartbeat_preserves_original_stop_reason(self):
        t = self.new_test()
        t.heartbeat(100.1)
        t.step(100.2, replace(ready(100.2), mode=0), None, 3, True)
        self.assertFalse(t.heartbeat(100.3))
        self.assertEqual(t.reason, "test_robot_not_ready")
        t = self.new_test()
        self.assertTrue(t.heartbeat(100.81))
        self.assertTrue(t.heartbeat(101))
        self.assertTrue(t.active)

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

    def jump_target(self, t, now, distance=3.8, sequence=None):
        return t.target(anchor(sequence_id=sequence, reference_adjusted={
            "range_valid": True, "distance_m": distance,
            "azimuth_deg": 30, "elevation_deg": 40}), now)

    def test_single_outlier_returns_after_three_fresh_samples(self):
        t = self.new_test()
        self.assertEqual(t.target(anchor(3.5, sequence_id=1), 100.05)[0], "test_range_reacquiring")
        for seq, now in enumerate((100.1, 100.15), 2):
            self.assertEqual(t.target(anchor(2.5, sequence_id=seq), now)[0], "test_range_reacquiring")
        self.assertIsNone(t.target(anchor(2.5, sequence_id=4), 100.2)[0])
        self.assertEqual(t.range_detail["recovery"], "returned_to_range")

    def test_lift_range_jump_pauses_zero_then_recovers_same_lease(self):
        t = self.new_test()
        deadline = t.until
        t.bearing_deg = 20
        t.heartbeat(100.05)
        t.step(100.05, ready(100.05), None, 3, True)
        self.assertGreater(t.yaw_fraction, 0)
        for now, seq in ((100.1, 1), (100.2, 2), (100.31, 3)):
            reason, distance = self.jump_target(t, now, sequence=seq)
            t.heartbeat(now)
            t.step(now, ready(now), reason, distance, True)
            self.assertTrue(t.active)
            if now < 100.31:
                self.assertEqual(reason, "test_range_reacquiring")
                self.assertEqual((t.fraction, t.yaw_fraction), (0, 0))
        self.assertIsNone(reason)
        self.assertGreater(t.yaw_fraction, 0)
        self.assertGreater(t.fraction, 0)  # recovered target may advance while turning
        self.assertEqual(t.until, deadline)
        self.assertEqual(t.range_detail["phase"], "recovered")
        self.assertAlmostEqual(t.range_detail["previous_m"], 2.5)
        self.assertAlmostEqual(t.range_detail["current_m"], 3.8)

    def test_repeated_frame_cannot_complete_range_recovery(self):
        t = self.new_test()
        for now in (100.1, 100.2, 100.35, 100.5):
            reason, distance = self.jump_target(t, now, sequence=1)
            t.heartbeat(now)
            t.step(now, ready(now), reason, distance, True)
            self.assertEqual(reason, "test_range_reacquiring")
            self.assertEqual((t.fraction, t.yaw_fraction), (0, 0))
        self.assertEqual(t.range_samples, 1)
        reason, distance = self.jump_target(t, 100.71, sequence=1)
        t.heartbeat(100.71)
        t.step(100.71, ready(100.71), reason, distance, True)
        self.assertEqual(t.reason, "test_waiting_target")
        self.assertTrue(t.active)
        self.assertEqual(t.range_detail["phase"], "failed")

    def test_unstable_range_stays_zero_then_recovers_without_new_start(self):
        t = self.new_test()
        for i, distance in enumerate((3.8, 1.2, 3.8, 1.2, 3.8, 1.2, 3.8, 1.2)):
            now = 100.1+i*.1
            reason, d = self.jump_target(t, now, distance, i)
            t.heartbeat(now)
            t.step(now, ready(now), reason, d, True)
            self.assertTrue(t.active)
            self.assertEqual((t.fraction, t.yaw_fraction), (0, 0))
        for i in range(20):
            now = 100.9+i*.1
            reason, d = t.target(anchor(), now)
            t.heartbeat(now)
            t.step(now, ready(now), reason, d, True)
        self.assertTrue(t.active)
        self.assertIsNone(t.target_wait_reason)
        self.assertGreater(t.fraction, 0)

    def test_lost_or_outside_target_waits_and_recovers_after_stability(self):
        for invalid in (anchor(raw_age_ms=301), anchor(tag_id=123),
                        anchor(reader_alive=False), anchor(distance=.4),
                        anchor(reference_adjusted={"range_valid": True, "distance_m": 3,
                               "azimuth_deg": 91, "elevation_deg": 0})):
            t = self.new_test()
            for i in range(1, 41):
                now = 100+i*.1
                reason, d = t.target(invalid, now)
                t.heartbeat(now)
                t.step(now, ready(now), reason, d, True)
                self.assertTrue(t.active)
                self.assertEqual(t.reason, "test_waiting_target")
                self.assertEqual((t.fraction, t.yaw_fraction), (0, 0))
            for i in range(12):
                now = 104.1+i*.1
                reason, d = t.target(anchor(), now)
                t.heartbeat(now)
                t.step(now, ready(now), reason, d, True)
                if i < 6:
                    self.assertEqual((t.fraction, t.yaw_fraction), (0, 0))
            self.assertTrue(t.active)
            self.assertIsNone(t.target_wait_reason)
            self.assertGreater(t.fraction, 0)
            t.stop()
            reason, d = t.target(anchor(), 105.3)
            t.step(105.3, ready(105.3), reason, d, True)
            self.assertFalse(t.active)

    def test_recovery_does_not_bypass_other_faults_or_deadline(self):
        for fault in ("mode", "invalid_velocity", "sender"):
            t = self.new_test()
            reason, d = self.jump_target(t, 100.1, sequence=1)
            t.heartbeat(100.1)
            t.step(100.1, ready(100.1), reason, d, True)
            now = 101 if fault == "heartbeat" else 100.2
            if fault != "heartbeat":
                t.heartbeat(now)
            state = (replace(ready(now), mode=0) if fault == "mode" else
                     replace(ready(now), vx=None) if fault == "invalid_velocity" else ready(now))
            t.step(now, state, reason, d, True, sender_fault=fault == "sender")
            self.assertFalse(t.active, fault)
            self.assertEqual((t.fraction, t.yaw_fraction), (0, 0))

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
        for x, until in ((.901, 110), (-.1, 110), (.1, 161)):
            with self.assertRaises(ValueError):
                s.set_test_axis(x, 100, 5, until, 100)
        self.assertEqual(s.permitted_velocity(100), (0, 0))  # normal SI gate remains closed

    def test_continuous_sender_requires_start_and_keeps_watchdogs(self):
        s = M20Session("unused", 1, settings=settings(straight_test_enabled=True))
        self.assertFalse(s.start_test_control(159, None))
        s.confirm_test_control(100)
        with self.assertRaises(ValueError):
            s.set_test_axis(.1, 159, 5, None, 159)
        self.assertTrue(s.start_test_control(159, None))
        self.assertFalse(s.start_test_control(159, None))
        for now in (159, 220, 10000):
            s._state = ready(now)
            s.set_test_axis(.1, now, 5, None, now)
            self.assertEqual(s.permitted_test_axis(now), .1)
        self.assertEqual(s.permitted_test_axis(10000.21), 0)
        s.stop_test(10001)
        self.assertFalse(s.start_test_control(10001, None))
        with self.assertRaises(ValueError):
            s.set_test_axis(.1, 10001, 5, None, 10001)
        s.confirm_test_control(10002)
        s.test_fault = True
        self.assertFalse(s.start_test_control(10002, None))
        s.confirm_test_control(10003)
        self.assertFalse(s.start_test_control(10063, None))  # prepare expiry retained
        s.confirm_test_control(10064)
        self.assertTrue(s.start_test_control(10064, None))
        s._state = ready(10064)
        s.set_test_axis(.1, 10064, 5, None, 10064)
        s.stop_test(10064.1)
        self.assertEqual(s.permitted_test_axis(10064.11), 0)
        self.assertFalse(s.start_test_control(10064.2, None))

    def test_socket_guard_rechecks_mode_epoch_speed_and_browser_deadline(self):
        for state, now in ((replace(ready(), mode=0), 100.1),
                           (replace(ready(), fault_epoch=6), 100.1),
                           (replace(ready(), vx=None), 100.1),
                           (ready(), 100.81)):
            s = M20Session("unused", 1, settings=settings(straight_test_enabled=True))
            s.confirm_test_control(100)
            s._state = state
            s.set_test_axis(.3, 100, 5, 110, 100)
            self.assertEqual(s.permitted_test_axis(now), 0)

    def test_segments_replan_without_zeroing_forward_or_yaw(self):
        t = self.new_test()
        t.heartbeat(100.1)
        t.bearing_deg = 30
        self.assertGreater(t.step(100.1, ready(100.1), None, 3, True), 0)
        end = t.turn.detail["until"]
        t.bearing_deg = -30
        t.heartbeat(100.2)
        t.step(100.2, ready(100.2), None, 3, True)
        self.assertEqual(t.yaw_fraction, .5)
        t.heartbeat(end)
        t.step(end, ready(end), None, 3, True)
        self.assertGreater(t.fraction, 0)
        self.assertEqual(t.yaw_fraction, -.5)
        self.assertEqual(t.reason, "test_turn_segment")
        self.assertEqual(t.turn.detail["started_at"], end)
        t.bearing_deg = 0
        t.heartbeat(end+.1)
        t.step(end+.1, ready(end+.1), None, 3, True)
        self.assertGreater(t.fraction, 0)
        self.assertEqual(t.yaw_fraction, 0)
        self.assertIsNone(t.turn.detail)

    def test_close_turn_preserved_despite_browser_loss(self):
        t = self.new_test()
        t.bearing_deg = 30
        self.assertGreater(t.step(100.05, ready(100.05), None, 3, True), 0)
        self.assertEqual(t.yaw_fraction, .5)
        t.heartbeat(100.1)
        t.step(100.1, ready(100.1), None, 3, True)
        self.assertGreater(t.yaw_fraction, 0)
        t.step(100.2, ready(100.2), None, 1, True)
        self.assertGreater(t.fraction, 0)
        self.assertEqual(t.yaw_fraction, .5)
        self.assertEqual(t.turn.detail["started_at"], 100.05)
        t.step(101, ready(101), None, 3, True)
        self.assertGreater(t.fraction, 0)
        self.assertTrue(t.active)

    def test_distance_boundaries_allow_forward_when_aligned_and_turn_when_offset(self):
        for distance in (.50001, .75, 1., 1.01, 1.69, 1.7, 1.71, 2.5, 4.):
            for angle in (-90, -30, -5, 0, 5, 30, 90):
                with self.subTest(distance=distance, angle=angle):
                    t = self.new_test()
                    t.heartbeat(100.1)
                    t.bearing_deg = angle
                    t.step(100.1, ready(100.1), None, distance, True)
                    self.assertGreater(t.fraction, 0)
                    self.assertEqual(t.yaw_fraction,
                                     math.copysign(.5, angle) if abs(angle) > 15 else 0)

    def test_below_minimum_range_still_waits_with_zero_axes(self):
        t = self.new_test()
        t.heartbeat(100.1)
        t.bearing_deg = 30
        t.step(100.1, ready(100.1), None, 1, True)
        a = anchor(reference_adjusted={"range_valid": True, "distance_m": .49,
                                      "azimuth_deg": 30, "elevation_deg": 0})
        reason, distance = t.target(a, 100.2)
        self.assertEqual(reason, "test_target_outside_corridor")
        t.step(100.2, ready(100.2), reason, distance, True)
        self.assertTrue(t.active)
        self.assertEqual((t.fraction, t.yaw_fraction), (0, 0))
        self.assertIsNone(t.turn.detail)

    def test_sender_limits_and_watchdog_cover_signed_yaw_too(self):
        s = M20Session("unused", 1, settings=settings(straight_test_enabled=True))
        s._state = ready()
        s.confirm_test_control(100)
        for yaw in (.5, -.5, .7, -.7, .9, -.9):
            s.set_test_axis(0, 100, 5, 110, 100, yaw=yaw)
            self.assertEqual(s.permitted_test_axes(100.1), (0, yaw))
        for yaw in (.901, -.901, math.nan):
            with self.assertRaises(ValueError):
                s.set_test_axis(0, 100, 5, 110, 100, yaw=yaw)
        for yaw in (.501, -.501, .7, -.7, .9, -.9):
            with self.assertRaises(ValueError):
                s.set_test_axis(.1, 100, 5, 110, 100, yaw=yaw)
        s._state = replace(ready(), vy=.081)
        self.assertEqual(s.permitted_test_axes(100.1), (0, -.9))
        s._state = replace(ready(), hes=1)
        self.assertEqual(s.permitted_test_axes(100.1), (0, 0))
        s._state = ready()
        self.assertEqual(s.permitted_test_axes(100.11), (0, 0))  # emergency-stop fault latches

    def test_finite_angular_speed_does_not_stop_active_controller_or_sender(self):
        for wz in (-2., -.436, -.337, .337, .436, 2.):
            t = self.new_test()
            t.heartbeat(100.1)
            t.bearing_deg = 30
            state = replace(ready(100.1), wz=wz)
            t.step(100.1, state, None, 3, True)
            self.assertTrue(t.active)
            self.assertEqual(t.yaw_fraction, .5)
            s = M20Session("unused", 1, settings=settings(straight_test_enabled=True))
            s.confirm_test_control(100)
            s._state = state
            s.set_test_axis(0, 100.1, 5, 110, 100.1, yaw=.5)
            self.assertEqual(s.permitted_test_axes(100.11), (0, .5))
            self.assertFalse(s.test_fault)
            starter = StraightTest(5435, 5435)
            starter.confirm(99)
            starter.target(anchor(), 99)
            target_reason, _ = starter.target(anchor(), 100)
            self.assertTrue(starter.start(100.11, state,
                starter.blockers(100.11, state, target_reason, True))[0])

    def test_invalid_angular_feedback_still_stops_controller_and_sender(self):
        for wz in (None, math.nan, math.inf, -math.inf, True):
            t = self.new_test()
            t.heartbeat(100.1)
            state = replace(ready(100.1), wz=wz)
            t.step(100.1, state, None, 3, True)
            self.assertFalse(t.active)
            s = M20Session("unused", 1, settings=settings(straight_test_enabled=True))
            s.confirm_test_control(100)
            s._state = state
            s.set_test_axis(0, 100.1, 5, 110, 100.1, yaw=.5)
            self.assertEqual(s.permitted_test_axes(100.11), (0, 0))
            self.assertTrue(s.test_fault)

    def test_linear_feedback_magnitude_never_blocks_start_controller_or_sender(self):
        for vx, vy in ((.31, .081), (-.8, -.2), (2., 1.)):
            state = replace(ready(100.1), vx=vx, vy=vy, wz=1., stationary_since=None)
            t = self.new_test()
            self.assertEqual(t.blockers(100.1, state, None, True), [])
            t.heartbeat(100.1)
            t.bearing_deg = 30
            t.step(100.1, state, None, 3, True)
            self.assertTrue(t.active)
            self.assertEqual(t.yaw_fraction, .5)
            s = M20Session("unused", 1, settings=settings(straight_test_enabled=True))
            s.confirm_test_control(100)
            s._state = state
            s.set_test_axis(0, 100.1, 5, 110, 100.1, yaw=.5)
            self.assertEqual(s.permitted_test_axes(100.11), (0, .5))
            self.assertFalse(s.test_fault)

    def test_invalid_linear_feedback_still_blocks_start_and_sender(self):
        for field in ("vx", "vy"):
            for value in (None, math.nan, math.inf, True):
                state = replace(ready(100.1), **{field: value})
                t = self.new_test()
                self.assertIn("test_velocity_invalid", t.blockers(100.1, state, None, True))
                s = M20Session("unused", 1, settings=settings(straight_test_enabled=True))
                s.confirm_test_control(100)
                s._state = state
                s.set_test_axis(0, 100.1, 5, 110, 100.1, yaw=.5)
                self.assertEqual(s.permitted_test_axes(100.11), (0, 0))
                self.assertTrue(s.test_fault)

    def test_reference_signed_fifty_percent_and_initial_deadband(self):
        for i, angle in enumerate((10, -10, 15, -15, 15.01, -15.01, 70, -70, 5, -5, 0)):
            t = self.new_test()
            now = 100.1+i*.05
            t.heartbeat(now)
            t.bearing_deg = angle
            t.step(now, ready(now), None, 3, True)
            expected = math.copysign(.5, angle) if abs(angle) > 15 else 0
            self.assertEqual(t.yaw_fraction, expected)

    def test_bearing_corridor_and_reference_sign_are_preserved(self):
        for angle in (-90, -89, -80, -70, -60, -30, 0, 30, 60, 70, 80, 89, 90):
            t = StraightTest(5435, 5435)
            a = anchor(reference_adjusted={"range_valid": True, "distance_m": 3,
                                          "azimuth_deg": angle, "elevation_deg": 0})
            t.target(a, 99)
            self.assertIsNone(t.target(a, 100)[0])
            self.assertEqual(t.bearing_deg, angle)
            self.assertTrue(t.start(100, ready(), [])[0])
            t.heartbeat(100.05)
            t.step(100.1, ready(100.1), None, 3, True)
            if abs(angle) >= 20:
                self.assertEqual(t.fraction, 0)  # Speed estimator is still warming.
                self.assertFalse(t.turn_first)
                self.assertGreater(t.yaw_fraction * angle, 0)
        for angle in (-90.01, 90.01):
            a = anchor(reference_adjusted={"range_valid": True, "distance_m": 3,
                                          "azimuth_deg": angle, "elevation_deg": 0})
            t = self.new_test()
            t.bearing_deg = 60
            t.heartbeat(100.1)
            t.step(100.1, ready(100.1), None, 3, True)
            self.assertNotEqual(t.yaw_fraction, 0)
            reason, distance = t.target(a, 100.2)
            self.assertEqual(reason, "test_target_outside_corridor")
            t.step(100.2, ready(100.2), reason, distance, True)
            self.assertEqual((t.fraction, t.yaw_fraction), (0, 0))
            self.assertTrue(t.active)
            self.assertEqual(t.reason, "test_waiting_target")
            t.target(anchor(), 100.3)
            reason, distance = t.target(anchor(), 101)
            t.heartbeat(100.6)
            t.heartbeat(101)
            t.step(101, ready(101), reason, distance, True)
            self.assertTrue(t.active)
            self.assertGreater(t.fraction, 0)

    def test_elevation_sixty_degree_boundary_waits_then_recovers(self):
        for elevation in (-60, -38, 0, 38, 60):
            t = StraightTest(5435, 5435)
            a = anchor(reference_adjusted={"range_valid": True, "distance_m": 3,
                "azimuth_deg": 0, "elevation_deg": elevation})
            t.target(a, 99)
            self.assertIsNone(t.target(a, 100)[0])
        for elevation in (-60.01, 60.01):
            t = self.new_test()
            t.heartbeat(100.1)
            a = anchor(reference_adjusted={"range_valid": True, "distance_m": 3,
                "azimuth_deg": 0, "elevation_deg": elevation})
            reason, distance = t.target(a, 100.2)
            self.assertEqual(reason, "test_target_outside_corridor")
            self.assertEqual(t.step(100.2, ready(100.2), reason, distance, True), 0)
            self.assertTrue(t.active)
            self.assertEqual(t.reason, "test_waiting_target")
            t.target(anchor(), 100.3)
            reason, distance = t.target(anchor(), 101)
            t.heartbeat(100.6)
            t.heartbeat(101)
            t.step(101, ready(101), reason, distance, True)
            self.assertTrue(t.active)
            self.assertGreater(t.fraction, 0)


if __name__ == "__main__":
    unittest.main()
