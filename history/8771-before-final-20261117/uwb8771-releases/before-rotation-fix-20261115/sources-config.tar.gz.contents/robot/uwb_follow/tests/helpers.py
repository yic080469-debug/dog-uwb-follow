"""Shared builders for the indoor test suite."""

from __future__ import annotations

import copy
import math
import struct
import time
from typing import Any, Iterable

from uwb_follow.config import AppConfig, parse_config
from uwb_follow.geometry import AnchorFix, TargetEstimate


def location_bytes(
    *,
    anchor_id: int = 0x0000AAA2,
    tag_id: int = 0x0000AAA1,
    distance_cm: int = 125,
    azimuth_deg: int = 18,
    elevation_deg: int = -54,
    tag_status: int = 0x1234,
    batch_sn: int = 11,
    sequence_id: int = 11,
    version: int = 0x0100,
    command: int = 0x2001,
    length: int = 0x0025,
    checksum: int | None = None,
    header: bytes = b"\xff\xff\xff\xff",
) -> bytes:
    body = header + struct.pack(
        ">HHHHIIIhhHH4s",
        length,
        sequence_id,
        command,
        version,
        anchor_id,
        tag_id,
        distance_cm,
        azimuth_deg,
        elevation_deg,
        tag_status,
        batch_sn,
        b"\x00" * 4,
    )
    assert len(body) == 36
    value = 0
    for byte in body:
        value ^= byte
    return body + bytes([value if checksum is None else checksum])


def heartbeat_bytes(
    *,
    anchor_id: int = 0x0000AAA1,
    sequence_id: int = 11,
    version: int = 0x0101,
    command: int = 0x2002,
    length: int = 0x0010,
    header: bytes = b"\xff\xff\xff\xff",
) -> bytes:
    return header + struct.pack(">HHHH I", length, sequence_id, command, version, anchor_id)


BASE_CONFIG: dict[str, Any] = {
    "config_version": 1,
    "mode": "shadow",
    "target": {"tag_id": 0x0000AAA1},
    "anchors": {
        "A": {
            "serial_port": "/dev/ttyS1",
            "anchor_id": 0x0000AAA2,
            "calibrated": True,
            "mount": {"x": 0.0, "y": 0.0, "z": 0.0, "yaw_deg": 0.0, "pitch_deg": 0.0, "roll_deg": 0.0},
            "azimuth_offset_deg": 0.0,
            "azimuth_invert": False,
            "elevation_offset_deg": 0.0,
            "reliable_azimuth_deg": 60.0,
            "limit_azimuth_deg": 90.0,
            "min_range_m": 0.2,
            "max_range_m": 8.0,
        },
        "B": {
            "serial_port": "/dev/ttyS3",
            "anchor_id": 0x0000AAA3,
            "calibrated": True,
            "mount": {"x": 0.0, "y": 0.0, "z": 0.0, "yaw_deg": 0.0, "pitch_deg": 0.0, "roll_deg": 0.0},
            "azimuth_offset_deg": 0.0,
            "azimuth_invert": False,
            "elevation_offset_deg": 0.0,
            "reliable_azimuth_deg": 60.0,
            "limit_azimuth_deg": 90.0,
            "min_range_m": 0.2,
            "max_range_m": 8.0,
        },
    },
    "calibration": {"calibrated": True, "distance_is_slant": True},
    "fusion": {
        "time_tolerance_ms": 120.0,
        "position_tolerance_m": 0.75,
        "select_quality_ratio": 2.0,
        "handover_smooth_ms": 400.0,
        "handover_jump_m": 2.0,
    },
    "control": {
        "follow_distance_m": 1.5,
        "distance_deadband_m": 0.2,
        "max_linear_mps": 0.1,
        "max_angular_rps": 0.15,
        "angular_deadband_deg": 5.0,
        "turn_first_threshold_deg": 20.0,
        "turn_threshold_hysteresis_deg": 5.0,
        "behind_threshold_deg": 90.0,
        "proximity_stop_m": 1.0,
        "max_linear_accel_mps2": 0.2,
        "max_angular_accel_rps2": 0.3,
        "control_hz": 10.0,
        "freshness_ms": 300.0,
        "kp_distance_per_m": 0.5,
        "kp_bearing_per_rad": 0.8,
    },
    "logging": {"level": "DEBUG", "directory": None, "max_bytes": 1048576, "backup_count": 3},
}


def config_dict(**overrides: Any) -> dict[str, Any]:
    data = copy.deepcopy(BASE_CONFIG)
    for key, value in overrides.items():
        if key in ("control", "fusion", "calibration", "target", "logging") and isinstance(value, dict):
            data[key].update(value)
        else:
            data[key] = value
    return data


def make_config(**overrides: Any) -> AppConfig:
    return parse_config(config_dict(**overrides))


def calibrated_config(**overrides: Any) -> AppConfig:
    return make_config(**overrides)


def with_anchor(config: dict[str, Any], name: str, **anchor_overrides: Any) -> dict[str, Any]:
    data = copy.deepcopy(config)
    data["anchors"][name].update(anchor_overrides)
    return data


class FakeClock:
    def __init__(self, start: float = 1000.0):
        self.now = start

    def __call__(self) -> float:
        return self.now

    def advance(self, seconds: float) -> float:
        self.now += seconds
        return self.now


class QueueSource:
    """Deterministic source for runtime tests; no device path attribute."""

    def __init__(self, chunks: Iterable[bytes] | None = None, error: Exception | None = None):
        self.chunks = list(chunks or [])
        self.error = error
        self.opened = False
        self.closed = False

    def open(self) -> None:
        self.opened = True

    def read(self, timeout: float) -> bytes:
        if self.error is not None:
            raise self.error
        if self.chunks:
            return self.chunks.pop(0)
        time.sleep(min(timeout, 0.01))
        return b""

    def close(self) -> None:
        self.closed = True


class OpenFailSource(QueueSource):
    def open(self) -> None:
        raise OSError("open refused")


def fix(
    anchor: str,
    x: float,
    y: float,
    *,
    quality: float = 1.0,
    received_at: float = 1000.0,
    valid: bool = True,
    reason: str | None = None,
    angle_tier: str = "reliable",
) -> AnchorFix:
    return AnchorFix(
        anchor=anchor,
        anchor_id=0xAAA2 if anchor == "A" else 0xAAA3,
        received_at=received_at,
        valid=valid,
        reason=reason,
        x=x if valid else None,
        y=y if valid else None,
        quality=quality if valid else 0.0,
        raw_distance_m=math.hypot(x, y),
        raw_azimuth_deg=0.0,
        raw_elevation_deg=0.0,
        used_azimuth_deg=0.0 if valid else None,
        angle_tier=angle_tier if valid else None,
    )


def target(
    x: float = 2.0,
    y: float = 0.0,
    *,
    quality: float = 1.0,
    updated_at: float = 1000.0,
    valid: bool = True,
    reason: str | None = None,
    raw_x: float | None = None,
    raw_y: float | None = None,
    raw_distance: float | None = None,
    raw_bearing: float | None = None,
) -> TargetEstimate:
    if not valid:
        return TargetEstimate(False, None, None, None, None, 0.0, (), reason, (), False, None)
    return TargetEstimate(
        valid=True,
        x=x,
        y=y,
        distance_m=math.hypot(x, y),
        bearing_rad=math.atan2(y, x),
        quality=quality,
        sources=("A",),
        reason=reason,
        fixes=(),
        smoothed=False,
        updated_at=updated_at,
        raw_x=raw_x,
        raw_y=raw_y,
        raw_distance_m=raw_distance,
        raw_bearing_rad=raw_bearing,
    )
