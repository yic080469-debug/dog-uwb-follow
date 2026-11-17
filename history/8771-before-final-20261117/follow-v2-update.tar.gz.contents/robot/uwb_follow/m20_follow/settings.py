"""Deployment settings; transport ports come only from the shared port registry."""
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
    return Settings(raw["host"], port, *(raw[k] for k in keys), float(duration))
