"""Configuration loading and validation.

Values that the site calibration has not confirmed stay ``None`` and the
calibration block stays ``calibrated: false``.  Loading such a file is allowed
(observation is still useful), but the controller refuses to produce anything
that looks executable.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping

VALID_MODES = ("shadow",)


class ConfigError(ValueError):
    """Raised when config.json is malformed or would weaken a safety rule."""


@dataclass(frozen=True)
class MountConfig:
    x: float
    y: float
    z: float
    yaw_deg: float
    pitch_deg: float
    roll_deg: float


@dataclass(frozen=True)
class AnchorConfig:
    name: str
    serial_port: str
    anchor_id: int | None
    mount: MountConfig
    calibrated: bool
    azimuth_offset_deg: float
    azimuth_invert: bool
    elevation_offset_deg: float
    reliable_azimuth_deg: float
    limit_azimuth_deg: float
    min_range_m: float
    max_range_m: float | None
    azimuth_calibration: tuple[tuple[float, float], ...] = ()
    max_abs_elevation_deg: float = 45.0
    distance_offset_m: float = 0.0

    def accepts_range(self, distance: float) -> bool:
        """A null upper bound disables only the maximum-distance gate."""
        return (math.isfinite(distance) and distance > 0 and distance >= self.min_range_m
                and (self.max_range_m is None or distance <= self.max_range_m))


@dataclass(frozen=True)
class TargetConfig:
    tag_id: int | None


@dataclass(frozen=True)
class CalibrationConfig:
    calibrated: bool
    distance_is_slant: bool | None


@dataclass(frozen=True)
class FusionConfig:
    time_tolerance_ms: float
    position_tolerance_m: float
    select_quality_ratio: float
    handover_smooth_ms: float
    handover_jump_m: float


@dataclass(frozen=True)
class ControlConfig:
    follow_distance_m: float
    distance_deadband_m: float
    max_linear_mps: float
    max_angular_rps: float
    angular_deadband_deg: float
    turn_first_threshold_deg: float
    turn_threshold_hysteresis_deg: float
    behind_threshold_deg: float
    proximity_stop_m: float
    max_linear_accel_mps2: float
    max_angular_accel_rps2: float
    control_hz: float
    freshness_ms: float
    kp_distance_per_m: float
    kp_bearing_per_rad: float


@dataclass(frozen=True)
class LoggingConfig:
    level: str
    directory: str | None
    max_bytes: int
    backup_count: int


@dataclass(frozen=True)
class AppConfig:
    mode: str
    target: TargetConfig
    anchors: tuple[AnchorConfig, ...]
    calibration: CalibrationConfig
    fusion: FusionConfig
    control: ControlConfig
    logging: LoggingConfig

    @property
    def calibration_ok(self) -> bool:
        return (
            self.calibration.calibrated
            and self.calibration.distance_is_slant is not None
            and all(anchor.calibrated for anchor in self.anchors)
        )


def _mapping(value: Any, where: str) -> Mapping[str, Any]:
    if not isinstance(value, Mapping):
        raise ConfigError(f"{where} must be a JSON object")
    return value


def _bool(node: Mapping[str, Any], key: str, where: str) -> bool:
    if key not in node:
        raise ConfigError(f"{where}.{key} is required")
    value = node[key]
    if not isinstance(value, bool):
        raise ConfigError(f"{where}.{key} must be true or false")
    return value


def _number(
    node: Mapping[str, Any],
    key: str,
    where: str,
    *,
    minimum: float | None = None,
    maximum: float | None = None,
) -> float:
    if key not in node:
        raise ConfigError(f"{where}.{key} is required")
    value = node[key]
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ConfigError(f"{where}.{key} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ConfigError(f"{where}.{key} must be finite")
    if minimum is not None and number < minimum:
        raise ConfigError(f"{where}.{key} must be >= {minimum}")
    if maximum is not None and number > maximum:
        raise ConfigError(f"{where}.{key} must be <= {maximum}")
    return number


def _optional_bool(node: Mapping[str, Any], key: str, where: str) -> bool | None:
    if key not in node:
        raise ConfigError(f"{where}.{key} is required")
    value = node[key]
    if value is None:
        return None
    if not isinstance(value, bool):
        raise ConfigError(f"{where}.{key} must be true, false or null")
    return value


def _optional_uint32(node: Mapping[str, Any], key: str, where: str) -> int | None:
    if key not in node:
        raise ConfigError(f"{where}.{key} is required")
    value = node[key]
    if value is None:
        return None
    if isinstance(value, bool) or not isinstance(value, int):
        raise ConfigError(f"{where}.{key} must be an integer or null")
    if not 0 <= value <= 0xFFFFFFFF:
        raise ConfigError(f"{where}.{key} must fit in uint32")
    return value


def _mount(node: Any, where: str) -> MountConfig:
    raw = _mapping(node, where)
    return MountConfig(
        x=_number(raw, "x", where),
        y=_number(raw, "y", where),
        z=_number(raw, "z", where),
        yaw_deg=_number(raw, "yaw_deg", where, minimum=-180.0, maximum=180.0),
        pitch_deg=_number(raw, "pitch_deg", where, minimum=-90.0, maximum=90.0),
        roll_deg=_number(raw, "roll_deg", where, minimum=-180.0, maximum=180.0),
    )


def validate_angle_table(value: Any) -> tuple[tuple[float, float], ...]:
    """Raw (after sign/offset) -> true local angle; no extrapolation allowed."""
    if not isinstance(value, list) or (value and len(value) < 3):
        raise ConfigError("azimuth_calibration requires at least three measured points")
    table = []
    for point in value:
        if not isinstance(point, (list, tuple)) or len(point) != 2:
            raise ConfigError("azimuth_calibration points must be [raw_deg, true_deg]")
        if any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) or abs(x) > 90 for x in point):
            raise ConfigError("azimuth_calibration angles must be finite within +/-90 degrees")
        table.append(tuple(float(x) for x in point))
    if any(b[0] <= a[0] or b[1] <= a[1] for a, b in zip(table, table[1:])):
        raise ConfigError("azimuth_calibration must be strictly increasing in both axes")
    return tuple(table)


def _anchor(name: str, node: Any) -> AnchorConfig:
    where = f"anchors.{name}"
    raw = _mapping(node, where)
    port = raw.get("serial_port")
    if not isinstance(port, str) or not port.startswith("/"):
        raise ConfigError(f"{where}.serial_port must be an absolute device path")
    reliable = _number(raw, "reliable_azimuth_deg", where, minimum=1.0, maximum=90.0)
    limit = _number(raw, "limit_azimuth_deg", where, minimum=1.0, maximum=90.0)
    if reliable > limit:
        raise ConfigError(f"{where}.reliable_azimuth_deg must be <= limit_azimuth_deg")
    min_range = _number(raw, "min_range_m", where, minimum=0.0)
    max_range = (None if raw.get("max_range_m") is None and "max_range_m" in raw
                 else _number(raw, "max_range_m", where, minimum=0.01))
    if max_range is not None and min_range >= max_range:
        raise ConfigError(f"{where}.min_range_m must be < max_range_m")
    return AnchorConfig(
        name=name,
        azimuth_calibration=validate_angle_table(raw.get("azimuth_calibration", [])),
        max_abs_elevation_deg=_number({"max_abs_elevation_deg": raw.get("max_abs_elevation_deg", 45.0)}, "max_abs_elevation_deg", where, minimum=1.0, maximum=80.0),
        serial_port=port,
        anchor_id=_optional_uint32(raw, "anchor_id", where),
        mount=_mount(raw.get("mount"), f"{where}.mount"),
        calibrated=_bool(raw, "calibrated", where),
        azimuth_offset_deg=_number(raw, "azimuth_offset_deg", where, minimum=-180.0, maximum=180.0),
        azimuth_invert=_bool(raw, "azimuth_invert", where),
        elevation_offset_deg=_number(raw, "elevation_offset_deg", where, minimum=-90.0, maximum=90.0),
        distance_offset_m=_number({"distance_offset_m": raw.get("distance_offset_m", 0.0)}, "distance_offset_m", where),
        reliable_azimuth_deg=reliable,
        limit_azimuth_deg=limit,
        min_range_m=min_range,
        max_range_m=max_range,
    )


def _fusion(node: Any) -> FusionConfig:
    raw = _mapping(node, "fusion")
    return FusionConfig(
        time_tolerance_ms=_number(raw, "time_tolerance_ms", "fusion", minimum=0.0, maximum=1000.0),
        position_tolerance_m=_number(raw, "position_tolerance_m", "fusion", minimum=0.01),
        select_quality_ratio=_number(raw, "select_quality_ratio", "fusion", minimum=1.0),
        handover_smooth_ms=_number(raw, "handover_smooth_ms", "fusion", minimum=0.0, maximum=2000.0),
        handover_jump_m=_number(raw, "handover_jump_m", "fusion", minimum=0.1),
    )


def _control(node: Any) -> ControlConfig:
    raw = _mapping(node, "control")
    control = ControlConfig(
        follow_distance_m=_number(raw, "follow_distance_m", "control", minimum=0.1),
        distance_deadband_m=_number(raw, "distance_deadband_m", "control", minimum=0.0),
        max_linear_mps=_number(raw, "max_linear_mps", "control", minimum=0.001, maximum=0.5),
        max_angular_rps=_number(raw, "max_angular_rps", "control", minimum=0.001, maximum=1.0),
        angular_deadband_deg=_number(raw, "angular_deadband_deg", "control", minimum=0.0, maximum=45.0),
        turn_first_threshold_deg=_number(raw, "turn_first_threshold_deg", "control", minimum=1.0, maximum=90.0),
        turn_threshold_hysteresis_deg=_number(raw, "turn_threshold_hysteresis_deg", "control", minimum=0.0, maximum=30.0),
        behind_threshold_deg=_number(raw, "behind_threshold_deg", "control", minimum=90.0, maximum=180.0),
        proximity_stop_m=_number(raw, "proximity_stop_m", "control", minimum=0.1),
        max_linear_accel_mps2=_number(raw, "max_linear_accel_mps2", "control", minimum=0.001),
        max_angular_accel_rps2=_number(raw, "max_angular_accel_rps2", "control", minimum=0.001),
        control_hz=_number(raw, "control_hz", "control", minimum=1.0, maximum=50.0),
        freshness_ms=_number(raw, "freshness_ms", "control", minimum=100.0, maximum=2000.0),
        kp_distance_per_m=_number(raw, "kp_distance_per_m", "control", minimum=0.0),
        kp_bearing_per_rad=_number(raw, "kp_bearing_per_rad", "control", minimum=0.0),
    )
    if control.follow_distance_m <= control.proximity_stop_m:
        raise ConfigError("control.follow_distance_m must be greater than proximity_stop_m")
    if control.distance_deadband_m >= control.follow_distance_m:
        raise ConfigError("control.distance_deadband_m must be smaller than follow_distance_m")
    if control.turn_first_threshold_deg <= control.angular_deadband_deg:
        raise ConfigError("control.turn_first_threshold_deg must be greater than angular_deadband_deg")
    if control.turn_first_threshold_deg - control.turn_threshold_hysteresis_deg <= control.angular_deadband_deg:
        raise ConfigError("turn threshold minus hysteresis must stay above the angular deadband")
    if control.behind_threshold_deg <= control.turn_first_threshold_deg:
        raise ConfigError("control.behind_threshold_deg must be greater than turn_first_threshold_deg")
    return control


def _logging(node: Any) -> LoggingConfig:
    raw = _mapping(node, "logging")
    directory = raw.get("directory")
    if directory is not None and not isinstance(directory, str):
        raise ConfigError("logging.directory must be a path string or null")
    level = raw.get("level", "INFO")
    if not isinstance(level, str):
        raise ConfigError("logging.level must be a string")
    return LoggingConfig(
        level=level.upper(),
        directory=directory,
        max_bytes=int(_number(raw, "max_bytes", "logging", minimum=1024.0)),
        backup_count=int(_number(raw, "backup_count", "logging", minimum=1.0, maximum=20.0)),
    )


def parse_config(raw: Any) -> AppConfig:
    root = _mapping(raw, "config")
    if root.get("config_version") != 1:
        raise ConfigError("config.config_version must be 1")

    mode = root.get("mode")
    if mode not in VALID_MODES:
        raise ConfigError(
            "config.mode must stay 'shadow': this indoor build has no motion output path"
        )

    target_raw = _mapping(root.get("target"), "target")
    target = TargetConfig(tag_id=_optional_uint32(target_raw, "tag_id", "target"))

    anchors_raw = _mapping(root.get("anchors"), "anchors")
    if set(anchors_raw.keys()) != {"A", "B"}:
        raise ConfigError("anchors must define exactly A and B")
    anchors = tuple(_anchor(name, anchors_raw[name]) for name in ("A", "B"))

    if anchors[0].serial_port == anchors[1].serial_port:
        raise ConfigError("anchors A and B must use different serial ports")
    known_anchor_ids = [a.anchor_id for a in anchors if a.anchor_id is not None]
    if len(known_anchor_ids) == 2 and known_anchor_ids[0] == known_anchor_ids[1]:
        raise ConfigError("anchors A and B must not share the same AnchorID")
    # IDs belong to independent anchor and tag namespaces. Field hardware
    # has both AnchorID=5435 and TagID=5435; filter by (anchor, tag).

    calibration_raw = _mapping(root.get("calibration"), "calibration")
    calibration = CalibrationConfig(
        calibrated=_bool(calibration_raw, "calibrated", "calibration"),
        distance_is_slant=_optional_bool(calibration_raw, "distance_is_slant", "calibration"),
    )
    if calibration.distance_is_slant is False:
        tilted = [
            anchor.name
            for anchor in anchors
            if anchor.calibrated
            and (abs(anchor.mount.pitch_deg) > 1e-9 or abs(anchor.mount.roll_deg) > 1e-9)
        ]
        if tilted:
            raise ConfigError(
                "calibration.distance_is_slant=false with a tilted mount is not supported for "
                f"anchors {tilted}: the vendor's horizontal-distance definition is unconfirmed; "
                "confirm the model or use distance_is_slant=true"
            )
    if calibration.calibrated:
        if calibration.distance_is_slant is None:
            raise ConfigError(
                "calibration.distance_is_slant must be confirmed before calibration.calibrated is true"
            )
        if target.tag_id is None:
            raise ConfigError(
                "target.tag_id must be bound before calibration.calibrated is true"
            )
        missing_anchor_ids = [a.name for a in anchors if a.anchor_id is None]
        if missing_anchor_ids:
            raise ConfigError(
                f"anchors {missing_anchor_ids} need a confirmed AnchorID before calibration.calibrated is true"
            )
        uncalibrated = [a.name for a in anchors if not a.calibrated]
        if uncalibrated:
            raise ConfigError(
                f"anchors {uncalibrated} must be calibrated before calibration.calibrated is true"
            )

    config = AppConfig(
        mode=mode,
        target=target,
        anchors=anchors,
        calibration=calibration,
        fusion=_fusion(root.get("fusion")),
        control=_control(root.get("control")),
        logging=_logging(root.get("logging")),
    )
    return config


def load_config(path: str | Path) -> AppConfig:
    config_path = Path(path)
    try:
        text = config_path.read_text(encoding="utf-8")
    except OSError as exc:
        raise ConfigError(f"cannot read {config_path}: {exc}") from exc
    try:
        raw = json.loads(text)
    except json.JSONDecodeError as exc:
        raise ConfigError(f"{config_path} is not valid JSON: {exc}") from exc
    return parse_config(raw)


def config_summary(config: AppConfig) -> dict[str, Any]:
    return {
        "mode": config.mode,
        "motion_output_enabled": False,
        "calibration": "ok" if config.calibration_ok else "uncalibrated",
        "distance_is_slant": config.calibration.distance_is_slant,
        "tag_id": config.target.tag_id,
        "anchors": {
            anchor.name: {
                "serial_port": anchor.serial_port,
                "anchor_id": anchor.anchor_id,
                "calibrated": anchor.calibrated,
            }
            for anchor in config.anchors
        },
        "control": {
            "follow_distance_m": config.control.follow_distance_m,
            "distance_deadband_m": config.control.distance_deadband_m,
            "max_linear_mps": config.control.max_linear_mps,
            "max_angular_rps": config.control.max_angular_rps,
            "freshness_ms": config.control.freshness_ms,
            "control_hz": config.control.control_hz,
        },
    }
