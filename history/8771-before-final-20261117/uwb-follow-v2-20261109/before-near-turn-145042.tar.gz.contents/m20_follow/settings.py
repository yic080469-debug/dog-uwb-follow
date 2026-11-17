"""Deployment settings; transport ports come only from the shared port registry."""
from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class Settings:
    host: str
    port: int
    enabled: bool
    exclusive: bool
    stop_verified: bool
    sensor_geometry_confirmed: bool
    arm_seconds: float
    avoidance_backend: str = "collision_monitor"
    axis_scale_confirmed: bool = False
    linear_full_scale_mps: float | None = None
    angular_full_scale_rps: float | None = None
    max_axis_fraction: float = 0.1
    native_avoidance_verified: bool = False
    straight_test_enabled: bool = False

    @property
    def native(self):
        return self.avoidance_backend == "native_assist"

    @property
    def axis_ready(self):
        return (self.axis_scale_confirmed and
                all(type(v) in (int, float) and math.isfinite(v) and v > 0
                    for v in (self.linear_full_scale_mps, self.angular_full_scale_rps)))


def load_settings(path, ports_path):
    raw = json.loads(Path(path).read_text(encoding="utf-8"))
    ports = json.loads(Path(ports_path).read_text(encoding="utf-8"))
    if not isinstance(raw.get("host"), str) or not raw["host"].strip():
        raise ValueError("host must be configured")
    key = raw.get("port_key", "m20s_control_tcp")
    port = ports.get(key)
    if type(port) is not int or not 1 <= port <= 65535:
        raise ValueError("control port must exist in default_ports.json")
    keys = ("enabled", "exclusive", "stop_verified", "sensor_geometry_confirmed")
    if any(type(raw.get(k)) is not bool for k in keys):
        raise ValueError("execution confirmations must be explicit booleans")
    duration = raw.get("arm_seconds", 30.0)
    if type(duration) not in (float, int) or not math.isfinite(duration) or not 0 < duration <= 60:
        raise ValueError("arm_seconds must be within (0, 60]")
    backend = raw.get("avoidance_backend", "collision_monitor")
    if backend not in ("collision_monitor", "native_assist"):
        raise ValueError("unknown avoidance_backend")
    confirmed = raw.get("axis_scale_confirmed", False)
    if type(confirmed) is not bool:
        raise ValueError("axis_scale_confirmed must be boolean")
    scales = (raw.get("linear_full_scale_mps"), raw.get("angular_full_scale_rps"))
    for value in scales:
        if value is not None and (type(value) not in (int, float) or not math.isfinite(value) or value <= 0):
            raise ValueError("axis full scales must be positive finite numbers or null")
    if confirmed and any(value is None for value in scales):
        raise ValueError("confirmed axis conversion requires both full scales")
    fraction = raw.get("max_axis_fraction", 0.1)
    if type(fraction) not in (int, float) or not math.isfinite(fraction) or not 0 < fraction <= 0.1:
        raise ValueError("max_axis_fraction must be within (0, 0.1]")
    verified = raw.get("native_avoidance_verified", False)
    if type(verified) is not bool:
        raise ValueError("native_avoidance_verified must be boolean")
    test_enabled = raw.get("straight_test_enabled", False)
    if type(test_enabled) is not bool or (test_enabled and backend != "native_assist"):
        raise ValueError("straight_test_enabled requires boolean and native_assist backend")
    return Settings(raw["host"], port, *(raw[k] for k in keys), float(duration),
                    backend, confirmed, *scales, float(fraction), verified, test_enabled)
