from __future__ import annotations

import copy
import tempfile
import unittest
from pathlib import Path

from helpers import BASE_CONFIG, config_dict
from uwb_follow.config import ConfigError, load_config, parse_config


class ShippedConfigTest(unittest.TestCase):
    def test_shipped_config_is_observation_only(self) -> None:
        config = load_config(Path(__file__).resolve().parents[1] / "config.json")
        self.assertEqual(config.mode, "shadow")
        self.assertFalse(config.calibration_ok)
        self.assertEqual(config.target.tag_id, 5435)
        self.assertEqual([anchor.anchor_id for anchor in config.anchors], [5436, 5435])
        self.assertEqual(config.anchors[0].serial_port, "/dev/ttyS1")
        self.assertEqual(config.anchors[1].serial_port, "/dev/ttyS3")


class ValidationTest(unittest.TestCase):
    def test_distance_offset_defaults_to_zero_and_requires_finite_number(self):
        self.assertEqual(parse_config(config_dict()).anchors[0].distance_offset_m, 0.)
        for value in (True, "-0.33", None, float("nan"), float("inf")):
            data = config_dict()
            data["anchors"]["B"]["distance_offset_m"] = value
            with self.assertRaises(ConfigError):
                parse_config(data)

    def assert_rejected(self, data: dict, needle: str) -> None:
        with self.assertRaises(ConfigError) as caught:
            parse_config(data)
        self.assertIn(needle, str(caught.exception))

    def test_mode_must_stay_shadow(self) -> None:
        data = copy.deepcopy(BASE_CONFIG)
        data["mode"] = "follow"
        self.assert_rejected(data, "shadow")

    def test_anchor_ids_must_differ(self) -> None:
        data = config_dict()
        data["anchors"]["B"]["anchor_id"] = data["anchors"]["A"]["anchor_id"]
        self.assert_rejected(data, "same AnchorID")

    def test_tag_and_anchor_namespaces_may_overlap(self) -> None:
        data = config_dict()
        data["target"]["tag_id"] = data["anchors"]["A"]["anchor_id"]
        self.assertTrue(parse_config(data).calibration_ok)

    def test_two_anchors_and_two_ports(self) -> None:
        data = config_dict()
        data["anchors"].pop("B")
        self.assert_rejected(data, "exactly A and B")

        data = config_dict()
        data["anchors"]["B"]["serial_port"] = data["anchors"]["A"]["serial_port"]
        self.assert_rejected(data, "different serial ports")

    def test_calibration_cannot_be_claimed_without_distance_model(self) -> None:
        data = config_dict()
        data["calibration"]["distance_is_slant"] = None
        self.assert_rejected(data, "distance_is_slant")

    def test_calibration_cannot_be_claimed_with_uncalibrated_anchor(self) -> None:
        data = config_dict()
        data["anchors"]["A"]["calibrated"] = False
        self.assert_rejected(data, "must be calibrated")

    def test_calibration_requires_bound_tag_and_anchor_ids(self) -> None:
        data = config_dict()
        data["target"]["tag_id"] = None
        self.assert_rejected(data, "tag_id")

        data = config_dict()
        data["anchors"]["B"]["anchor_id"] = None
        self.assert_rejected(data, "AnchorID")

    def test_unconfirmed_ids_are_allowed(self) -> None:
        data = config_dict()
        data["target"]["tag_id"] = None
        data["anchors"]["A"]["anchor_id"] = None
        data["anchors"]["B"]["anchor_id"] = None
        data["calibration"] = {"calibrated": False, "distance_is_slant": None}
        for name in ("A", "B"):
            data["anchors"][name]["calibrated"] = False
        config = parse_config(data)
        self.assertFalse(config.calibration_ok)
        self.assertIsNone(config.target.tag_id)

    def test_speed_and_geometry_limits(self) -> None:
        data = config_dict()
        data["control"]["max_linear_mps"] = 0.6
        self.assert_rejected(data, "max_linear_mps")

        data = config_dict()
        data["control"]["follow_distance_m"] = 0.9
        self.assert_rejected(data, "follow_distance_m")

        data = config_dict()
        data["control"]["turn_first_threshold_deg"] = 4.0
        self.assert_rejected(data, "turn_first_threshold_deg")

        data = config_dict()
        data["control"]["behind_threshold_deg"] = 15.0
        self.assert_rejected(data, "behind_threshold_deg")

    def test_non_finite_values_are_rejected(self) -> None:
        data = config_dict()
        data["control"]["kp_distance_per_m"] = float("nan")
        self.assert_rejected(data, "finite")

    def test_bool_is_not_an_id(self) -> None:
        data = config_dict()
        data["target"]["tag_id"] = True
        self.assert_rejected(data, "integer")

    def test_unknown_anchor_name_is_rejected(self) -> None:
        data = config_dict()
        data["anchors"]["C"] = copy.deepcopy(data["anchors"]["A"])
        self.assert_rejected(data, "exactly A and B")

    def test_invalid_azimuth_window(self) -> None:
        data = config_dict()
        data["anchors"]["A"]["reliable_azimuth_deg"] = 95.0
        self.assert_rejected(data, "reliable_azimuth_deg")

    def test_horizontal_distance_model_with_tilted_mount_is_rejected(self) -> None:
        data = config_dict(calibration={"calibrated": True, "distance_is_slant": False})
        data["anchors"]["A"]["mount"]["pitch_deg"] = 30.0
        self.assert_rejected(data, "tilted mount")

    def test_horizontal_distance_model_on_level_mount_is_allowed(self) -> None:
        data = config_dict(calibration={"calibrated": True, "distance_is_slant": False})
        config = parse_config(data)
        self.assertFalse(config.calibration.distance_is_slant)
        self.assertTrue(config.calibration_ok)


class PreflightTest(unittest.TestCase):
    def test_missing_serial_device_is_reported(self) -> None:
        from uwb_follow.__main__ import preflight_problems

        config = parse_config(config_dict())
        log_dir = Path(tempfile.mkdtemp()) / "logs"
        from unittest.mock import patch
        with patch("uwb_follow.__main__.os.path.exists", return_value=False):
            problems = preflight_problems(config, str(Path(tempfile.mkdtemp()) / "config.json"), str(log_dir))
        self.assertTrue(any("/dev/ttyS1" in problem for problem in problems))
        self.assertTrue(any("/dev/ttyS3" in problem for problem in problems))

    def test_unwritable_log_directory_is_reported(self) -> None:
        from uwb_follow.__main__ import preflight_problems

        config = parse_config(config_dict())
        blocker = Path(tempfile.mkdtemp()) / "logs"
        blocker.write_text("x", encoding="utf-8")
        problems = preflight_problems(config, "config.json", str(blocker))
        self.assertTrue(any("log directory is not writable" in problem for problem in problems))


if __name__ == "__main__":
    unittest.main()
