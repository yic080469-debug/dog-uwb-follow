from __future__ import annotations

import math
import unittest

from helpers import make_config, target
from uwb_follow.controller import FollowController, Phase


class ControllerTest(unittest.TestCase):
    def setUp(self) -> None:
        self.config = make_config().control
        self.controller = FollowController(self.config)

    def run_ticks(
        self,
        distance: float,
        bearing_deg: float = 0.0,
        ticks: int = 1,
        *,
        calibration_ok: bool = True,
        start: float = 1000.0,
    ):
        command = None
        for index in range(ticks):
            now = start + index * 0.1
            estimate = target(
                distance * math.cos(math.radians(bearing_deg)),
                distance * math.sin(math.radians(bearing_deg)),
                updated_at=now,
            )
            command = self.controller.compute(estimate, calibration_ok, now)
        assert command is not None
        return command

    def test_no_target_stops_immediately(self) -> None:
        command = self.controller.compute(None, True, 1000.0)
        self.assertEqual((command.vx, command.wz), (0.0, 0.0))
        self.assertEqual(command.phase, Phase.NO_TARGET)
        self.assertIn("shadow_mode", command.blocked)
        self.assertFalse(command.motion_output_enabled)

    def test_uncalibrated_stops(self) -> None:
        command = self.run_ticks(2.5, calibration_ok=False)
        self.assertEqual((command.vx, command.wz), (0.0, 0.0))
        self.assertEqual(command.phase, Phase.UNCALIBRATED)
        self.assertIn("uncalibrated", command.blocked)

    def test_stale_target_stops(self) -> None:
        estimate = target(2.5, 0.0, updated_at=999.6)
        command = self.controller.compute(estimate, True, 1000.0)
        self.assertEqual((command.vx, command.wz), (0.0, 0.0))
        self.assertEqual(command.reason, "target_stale")

    def test_too_close_stops_forward_and_rotation(self) -> None:
        command = self.run_ticks(0.9, bearing_deg=40.0)
        self.assertEqual((command.vx, command.wz), (0.0, 0.0))
        self.assertEqual(command.phase, Phase.TOO_CLOSE)

    def test_proximity_boundary_is_not_a_stop(self) -> None:
        command = self.run_ticks(1.0)
        self.assertEqual(command.vx, 0.0)
        self.assertEqual(command.phase, Phase.HOLD)

    def test_target_behind_stops_without_turning_around(self) -> None:
        command = self.run_ticks(2.0, bearing_deg=150.0)
        self.assertEqual((command.vx, command.wz), (0.0, 0.0))
        self.assertEqual(command.phase, Phase.BEHIND)

    def test_large_offset_turns_in_place_first(self) -> None:
        command = self.run_ticks(2.0, bearing_deg=30.0, ticks=5)
        self.assertEqual(command.vx, 0.0)
        self.assertEqual(command.phase, Phase.ALIGN)
        self.assertAlmostEqual(command.wz, self.config.max_angular_rps)
        self.assertGreater(command.wz, 0.0)

    def test_turn_threshold_hysteresis(self) -> None:
        self.run_ticks(2.0, bearing_deg=25.0)
        still_turning = self.run_ticks(2.0, bearing_deg=18.0, start=1000.1)
        self.assertEqual(still_turning.phase, Phase.ALIGN)
        released = self.run_ticks(2.0, bearing_deg=14.0, start=1000.2)
        self.assertNotEqual(released.phase, Phase.ALIGN)
        self.assertGreater(released.vx, 0.0)

    def test_forward_within_speed_limit_and_no_backwards(self) -> None:
        command = self.run_ticks(5.0, ticks=10)
        self.assertAlmostEqual(command.vx, self.config.max_linear_mps)
        self.assertEqual(command.wz, 0.0)
        self.assertEqual(command.phase, Phase.ADVANCE)

        close = self.run_ticks(1.2, ticks=10, start=2000.0)
        self.assertEqual(close.vx, 0.0)
        self.assertGreaterEqual(close.vx, 0.0)
        self.assertEqual(close.phase, Phase.HOLD)

    def test_distance_deadband_holds(self) -> None:
        command = self.run_ticks(1.6, ticks=2)
        self.assertEqual(command.vx, 0.0)
        self.assertEqual(command.phase, Phase.HOLD)

    def test_angular_deadband_suppresses_yaw(self) -> None:
        command = self.run_ticks(2.5, bearing_deg=3.0)
        self.assertGreater(command.vx, 0.0)
        self.assertEqual(command.wz, 0.0)

    def test_small_offset_corrects_while_advancing(self) -> None:
        command = self.run_ticks(2.5, bearing_deg=12.0, ticks=5)
        self.assertEqual(command.phase, Phase.ADVANCE)
        self.assertGreater(command.vx, 0.0)
        self.assertGreater(command.wz, 0.0)

    def test_safety_stop_bypasses_ramp(self) -> None:
        self.run_ticks(5.0, ticks=5)
        command = self.controller.compute(None, True, 1000.5)
        self.assertEqual((command.vx, command.wz), (0.0, 0.0))

    def test_acceleration_ramp_is_limited(self) -> None:
        first = self.run_ticks(5.0, ticks=1)
        self.assertAlmostEqual(first.vx, self.config.max_linear_accel_mps2 / self.config.control_hz)

    def test_every_result_is_shadow_only(self) -> None:
        command = self.run_ticks(2.5)
        self.assertFalse(command.motion_output_enabled)
        self.assertIn("shadow_mode", command.blocked)

    def test_smoothed_distance_cannot_hide_proximity(self) -> None:
        estimate = target(1.8, 0.0, updated_at=1000.0, raw_x=0.9, raw_distance=0.9, raw_bearing=0.0)
        command = self.controller.compute(estimate, True, 1000.0)
        self.assertEqual(command.phase, Phase.TOO_CLOSE)
        self.assertEqual((command.vx, command.wz), (0.0, 0.0))

    def test_side_and_rear_half_plane_is_not_followed(self) -> None:
        for bearing_deg in (90.0, 100.0, 120.0, 179.0, -90.0, -120.0):
            with self.subTest(bearing=bearing_deg):
                controller = FollowController(self.config)
                estimate = target(
                    2.5 * math.cos(math.radians(bearing_deg)),
                    2.5 * math.sin(math.radians(bearing_deg)),
                    updated_at=1000.0,
                )
                command = controller.compute(estimate, True, 1000.0)
                self.assertEqual(command.phase, Phase.BEHIND)
                self.assertEqual((command.vx, command.wz), (0.0, 0.0))

    def test_just_inside_ninety_degrees_may_align(self) -> None:
        command = self.run_ticks(2.5, bearing_deg=89.0, ticks=3)
        self.assertNotEqual(command.phase, Phase.BEHIND)
        self.assertEqual(command.vx, 0.0)

    def test_non_finite_or_future_target_is_rejected(self) -> None:
        nan_target = target(float("nan"), 0.0, updated_at=1000.0)
        command = self.controller.compute(nan_target, True, 1000.0)
        self.assertEqual((command.vx, command.wz), (0.0, 0.0))
        self.assertEqual(command.reason, "non_finite_target")

        future = target(2.5, 0.0, updated_at=1010.0)
        command = self.controller.compute(future, True, 1000.0)
        self.assertEqual((command.vx, command.wz), (0.0, 0.0))
        self.assertEqual(command.reason, "target_time_future")


if __name__ == "__main__":
    unittest.main()
