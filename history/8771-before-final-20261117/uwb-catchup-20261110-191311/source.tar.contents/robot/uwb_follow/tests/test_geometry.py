from __future__ import annotations

import math
import unittest
from dataclasses import replace

from helpers import config_dict, fix, make_config, with_anchor
from uwb_follow.config import parse_config
from uwb_follow.geometry import (
    CalibrationError,
    FusionTracker,
    Observation,
    observation_to_body,
)


def observation(
    distance: float = 2.0,
    azimuth: float = 0.0,
    elevation: float = 0.0,
    received_at: float = 1000.0,
) -> Observation:
    return Observation(
        anchor="A",
        distance_m=distance,
        azimuth_deg=azimuth,
        elevation_deg=elevation,
        received_at=received_at,
        anchor_id=0xAAA2,
        tag_id=0xAAA1,
    )


class BodyFrameTest(unittest.TestCase):
    def test_reference_offsets_are_applied_before_projection_and_keep_raw_values(self):
        config = make_config()
        anchor = replace(config.anchors[0], distance_offset_m=-.33,
                         azimuth_offset_deg=1., elevation_offset_deg=-23.)
        result = observation_to_body(observation(2.33, -1., 23.), anchor, config.calibration)
        self.assertTrue(result.valid)
        self.assertAlmostEqual(result.x, 2.)
        self.assertAlmostEqual(result.y, 0.)
        self.assertEqual(result.used_azimuth_deg, 0.)
        self.assertEqual(result.raw_distance_m, 2.33)
        self.assertEqual(result.raw_azimuth_deg, -1.)
        self.assertEqual(result.raw_elevation_deg, 23.)

    def test_distance_offset_cannot_clamp_or_rescue_invalid_ranges(self):
        config = make_config()
        anchor = replace(config.anchors[0], distance_offset_m=-.33)
        for distance in (.2, .4, 9.):
            result = observation_to_body(observation(distance), anchor, config.calibration)
            self.assertFalse(result.valid)
            self.assertEqual(result.reason, "range_out_of_range")
        anchor = replace(anchor, distance_offset_m=.5)
        self.assertFalse(observation_to_body(observation(0.), anchor, config.calibration).valid)

    def test_forward_and_left(self) -> None:
        config = make_config()
        anchor = config.anchors[0]
        forward = observation_to_body(observation(2.0, 0.0), anchor, config.calibration)
        self.assertTrue(forward.valid)
        self.assertAlmostEqual(forward.x, 2.0, places=6)
        self.assertAlmostEqual(forward.y, 0.0, places=6)
        self.assertEqual(forward.angle_tier, "reliable")

        left = observation_to_body(observation(2.0, 90.0), anchor, config.calibration)
        self.assertAlmostEqual(left.x, 0.0, places=6)
        self.assertAlmostEqual(left.y, 2.0, places=6)

    def test_azimuth_invert_and_offset(self) -> None:
        data = config_dict()
        data = with_anchor(data, "A", azimuth_invert=True)
        config = parse_config(data)
        fix_result = observation_to_body(observation(2.0, 90.0), config.anchors[0], config.calibration)
        self.assertAlmostEqual(fix_result.y, -2.0, places=6)

        data = with_anchor(config_dict(), "A", azimuth_offset_deg=-10.0)
        config = parse_config(data)
        fix_result = observation_to_body(observation(2.0, 10.0), config.anchors[0], config.calibration)
        self.assertAlmostEqual(fix_result.used_azimuth_deg, 0.0, places=6)
        self.assertAlmostEqual(fix_result.x, 2.0, places=6)

    def test_slant_distance_projects_elevation(self) -> None:
        config = make_config()
        result = observation_to_body(observation(2.0, 0.0, 30.0), config.anchors[0], config.calibration)
        self.assertAlmostEqual(result.x, math.sqrt(3.0), places=6)

    def test_horizontal_distance_model_does_not_multiply_cos(self) -> None:
        config = make_config(calibration={"calibrated": True, "distance_is_slant": False})
        result = observation_to_body(observation(2.0, 0.0, 30.0), config.anchors[0], config.calibration)
        self.assertAlmostEqual(result.x, 2.0, places=6)

    def test_extreme_elevation_cannot_collapse_distance(self):
        config = make_config()
        result = observation_to_body(observation(3.0, 0.0, 89.0), config.anchors[0], config.calibration)
        self.assertFalse(result.valid)
        self.assertEqual(result.reason, "elevation_out_of_range")

    def test_angle_table_interpolates_but_never_extrapolates(self):
        config = make_config()
        anchor = replace(config.anchors[0], azimuth_calibration=((-50., -60.), (0., 0.), (50., 60.)))
        result = observation_to_body(observation(2, 25), anchor, config.calibration)
        self.assertAlmostEqual(result.used_azimuth_deg, 30)
        outside = observation_to_body(observation(2, 51), anchor, config.calibration)
        self.assertFalse(outside.valid)
        self.assertEqual(outside.reason, "outside_calibrated_angles")

    def test_horizontal_model_with_tilted_mount_is_refused(self) -> None:
        config = make_config(calibration={"calibrated": True, "distance_is_slant": False})
        tilted = replace(
            config.anchors[0],
            mount=replace(config.anchors[0].mount, pitch_deg=30.0),
        )
        result = observation_to_body(observation(2.0, 0.0, 45.0), tilted, config.calibration)
        self.assertFalse(result.valid)
        self.assertEqual(result.reason, "horizontal_model_tilt_unsupported")

    def test_mount_rotation_and_translation(self) -> None:
        data = with_anchor(
            config_dict(),
            "A",
            mount={"x": 0.5, "y": 0.0, "z": 0.0, "yaw_deg": 90.0, "pitch_deg": 0.0, "roll_deg": 0.0},
        )
        config = parse_config(data)
        result = observation_to_body(observation(2.0, 0.0), config.anchors[0], config.calibration)
        self.assertAlmostEqual(result.x, 0.5, places=6)
        self.assertAlmostEqual(result.y, 2.0, places=6)

    def test_edge_angle_is_degraded_not_silently_trusted(self) -> None:
        config = make_config()
        edge = observation_to_body(observation(2.0, 89.0), config.anchors[0], config.calibration)
        self.assertTrue(edge.valid)
        self.assertEqual(edge.angle_tier, "degraded")
        self.assertLess(edge.quality, 0.5)

        outside = observation_to_body(observation(2.0, 95.0), config.anchors[0], config.calibration)
        self.assertFalse(outside.valid)
        self.assertEqual(outside.reason, "angle_out_of_range")

    def test_range_limits(self) -> None:
        config = make_config()
        near = observation_to_body(observation(0.1, 0.0), config.anchors[0], config.calibration)
        far = observation_to_body(observation(9.0, 0.0), config.anchors[0], config.calibration)
        self.assertEqual(near.reason, "range_out_of_range")
        self.assertEqual(far.reason, "range_out_of_range")

    def test_non_finite_is_invalid(self) -> None:
        config = make_config()
        result = observation_to_body(
            observation(float("nan"), 0.0), config.anchors[0], config.calibration
        )
        self.assertFalse(result.valid)
        self.assertEqual(result.reason, "non_finite")

    def test_uncalibrated_refuses_body_coordinates(self) -> None:
        config = make_config(calibration={"calibrated": False, "distance_is_slant": None})
        with self.assertRaises(CalibrationError):
            observation_to_body(observation(2.0, 0.0), config.anchors[0], config.calibration)


class FusionTest(unittest.TestCase):
    def setUp(self) -> None:
        config = make_config()
        self.tracker = FusionTracker(config.fusion, freshness_s=config.control.freshness_ms / 1000.0)

    def test_single_anchor(self) -> None:
        estimate = self.tracker.update((fix("A", 2.0, 0.0),), now=1000.0)
        self.assertTrue(estimate.valid)
        self.assertEqual(estimate.sources, ("A",))
        self.assertAlmostEqual(estimate.distance_m, 2.0)
        self.assertIsNone(estimate.reason)

    def test_weighted_fusion(self) -> None:
        estimate = self.tracker.update(
            (fix("A", 2.0, 0.0, quality=1.0), fix("B", 2.4, 0.0, quality=0.5)),
            now=1000.0,
        )
        self.assertTrue(estimate.valid)
        self.assertAlmostEqual(estimate.x, 2.1333333, places=5)
        self.assertEqual(estimate.sources, ("A", "B"))
        self.assertAlmostEqual(estimate.quality, 0.75)

    def test_time_skew_does_not_average(self) -> None:
        estimate = self.tracker.update(
            (
                fix("A", 2.0, 0.0, received_at=1000.0),
                fix("B", 2.4, 0.0, received_at=1000.2),
            ),
            now=1000.2,
        )
        self.assertTrue(estimate.valid)
        self.assertEqual(estimate.sources, ("B",))
        self.assertEqual(estimate.reason, "peer_time_skew")
        self.assertAlmostEqual(estimate.x, 2.4)

    def test_contradiction_is_invalid_when_neither_anchor_wins(self) -> None:
        estimate = self.tracker.update(
            (fix("A", 2.0, 0.0, quality=1.0), fix("B", 4.0, 0.0, quality=1.0)),
            now=1000.0,
        )
        self.assertFalse(estimate.valid)
        self.assertEqual(estimate.reason, "anchors_disagree")

    def test_contradiction_selects_clearly_better_anchor(self) -> None:
        estimate = self.tracker.update(
            (fix("A", 2.0, 0.0, quality=1.0), fix("B", 4.0, 0.0, quality=0.2)),
            now=1000.0,
        )
        self.assertTrue(estimate.valid)
        self.assertEqual(estimate.sources, ("A",))
        self.assertEqual(estimate.reason, "anchors_disagree_selected_A")

    def test_handover_is_smoothed_briefly(self) -> None:
        first = self.tracker.update((fix("A", 2.0, 0.0, received_at=1000.0),), now=1000.0)
        self.assertFalse(first.smoothed)
        switched = self.tracker.update((fix("B", 2.4, 0.0, received_at=1000.02),), now=1000.02)
        self.assertTrue(switched.smoothed)
        self.assertTrue(2.15 < switched.x < 2.25)
        self.assertAlmostEqual(switched.raw_x, 2.4, places=6)
        middle = self.tracker.update((fix("B", 2.4, 0.0, received_at=1000.20),), now=1000.20)
        self.assertTrue(middle.smoothed)
        # The historical contribution expires with the freshness limit; the
        # blend must not keep a stale A position alive.
        expired = self.tracker.update((fix("B", 2.4, 0.0, received_at=1000.40),), now=1000.40)
        self.assertFalse(expired.smoothed)
        self.assertAlmostEqual(expired.x, 2.4, places=6)
        later = self.tracker.update((fix("B", 2.4, 0.0, received_at=1000.50),), now=1000.50)
        self.assertFalse(later.smoothed)
        self.assertAlmostEqual(later.x, 2.4, places=6)

    def test_handover_after_gap_is_not_smoothed(self) -> None:
        self.tracker.update((fix("A", 2.0, 0.0, received_at=1000.0),), now=1000.0)
        estimate = self.tracker.update((fix("B", 2.4, 0.0, received_at=1001.0),), now=1001.0)
        self.assertFalse(estimate.smoothed)
        self.assertAlmostEqual(estimate.x, 2.4)

    def test_handover_jump_is_invalid_not_interpolated(self) -> None:
        self.tracker.update((fix("A", 2.0, 0.0, received_at=1000.0),), now=1000.0)
        estimate = self.tracker.update((fix("B", 6.0, 0.0, received_at=1000.02),), now=1000.02)
        self.assertFalse(estimate.valid)
        self.assertFalse(estimate.smoothed)
        self.assertEqual(estimate.reason, "handover_discontinuity")

    def test_same_source_jump_is_invalid(self) -> None:
        self.tracker.update((fix("A", 2.0, 0.0, received_at=1000.0),), now=1000.0)
        estimate = self.tracker.update((fix("A", 6.0, 0.0, received_at=1000.02),), now=1000.02)
        self.assertFalse(estimate.valid)
        self.assertEqual(estimate.reason, "target_jump")

    def test_single_anchor_in_edge_angle_is_not_used_alone(self) -> None:
        estimate = self.tracker.update(
            (fix("A", 2.0, 0.0, quality=0.35, angle_tier="degraded"),),
            now=1000.0,
        )
        self.assertFalse(estimate.valid)
        self.assertEqual(estimate.reason, "single_anchor_degraded")

    def test_reliable_anchor_wins_over_degraded_contradiction(self) -> None:
        estimate = self.tracker.update(
            (
                fix("A", 2.0, 0.0, quality=1.0, angle_tier="reliable"),
                fix("B", 4.0, 0.0, quality=0.35, angle_tier="degraded"),
            ),
            now=1000.0,
        )
        self.assertTrue(estimate.valid)
        self.assertEqual(estimate.sources, ("A",))

    def test_degraded_pair_disagreement_is_invalid(self) -> None:
        estimate = self.tracker.update(
            (
                fix("A", 2.0, 0.0, quality=0.35, angle_tier="degraded"),
                fix("B", 4.0, 0.0, quality=0.3, angle_tier="degraded"),
            ),
            now=1000.0,
        )
        self.assertFalse(estimate.valid)
        self.assertEqual(estimate.reason, "anchors_disagree")

    def test_time_skew_to_degraded_anchor_is_invalid(self) -> None:
        estimate = self.tracker.update(
            (
                fix("A", 2.0, 0.0, received_at=1000.0, angle_tier="reliable"),
                fix("B", 2.1, 0.0, received_at=1000.2, quality=0.35, angle_tier="degraded"),
            ),
            now=1000.2,
        )
        self.assertFalse(estimate.valid)
        self.assertEqual(estimate.reason, "peer_time_skew_degraded")

    def test_stale_fixes_are_invalid(self) -> None:
        estimate = self.tracker.update((fix("A", 2.0, 0.0, received_at=1000.0),), now=1000.5)
        self.assertFalse(estimate.valid)
        self.assertEqual(estimate.reason, "no_fresh_fix")

    def test_loss_is_not_hidden_by_previous_position(self) -> None:
        self.tracker.update((fix("A", 2.0, 0.0, received_at=1000.0),), now=1000.0)
        estimate = self.tracker.update((), now=1000.4)
        self.assertFalse(estimate.valid)
        self.assertIsNone(estimate.x)


if __name__ == "__main__":
    unittest.main()
