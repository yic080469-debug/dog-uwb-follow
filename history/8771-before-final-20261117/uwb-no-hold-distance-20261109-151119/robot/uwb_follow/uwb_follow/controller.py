"""Shadow velocity calculation.

The controller is pure: it reads a target estimate and returns the velocity it
*would* execute.  It has no publisher, client or socket, and every result is
marked ``motion_output_enabled=False``.  Safety stops bypass the normal
acceleration ramp.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum

from .config import ControlConfig
from .geometry import TargetEstimate


class Phase(str, Enum):
    BOOT = "boot"
    NO_TARGET = "no_target"
    UNCALIBRATED = "uncalibrated"
    TOO_CLOSE = "too_close"
    BEHIND = "behind"
    ALIGN = "align"
    ADVANCE = "advance"
    HOLD = "hold"


@dataclass(frozen=True)
class PlannedVelocity:
    vx: float
    wz: float
    phase: Phase
    reason: str
    blocked: tuple[str, ...]
    motion_output_enabled: bool = False


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


def _ramp(previous: float, target: float, max_delta: float) -> float:
    if target >= previous:
        return min(target, previous + max_delta)
    return max(target, previous - max_delta)


class FollowController:
    def __init__(self, config: ControlConfig):
        self._config = config
        self._dt = 1.0 / config.control_hz
        self._previous_vx = 0.0
        self._previous_wz = 0.0
        self._turning = False

    def reset(self) -> None:
        self._previous_vx = 0.0
        self._previous_wz = 0.0
        self._turning = False

    def compute(
        self,
        target: TargetEstimate | None,
        calibration_ok: bool,
        now: float,
    ) -> PlannedVelocity:
        config = self._config
        if not calibration_ok:
            return self._stop(Phase.UNCALIBRATED, "uncalibrated")
        if target is None or not target.valid:
            reason = target.reason if target is not None and target.reason else "no_target"
            return self._stop(Phase.NO_TARGET, reason)
        if target.updated_at is None or not math.isfinite(target.updated_at):
            return self._stop(Phase.NO_TARGET, "target_time_invalid")
        if target.updated_at > now + 0.05:
            return self._stop(Phase.NO_TARGET, "target_time_future")
        if now - target.updated_at > config.freshness_ms / 1000.0:
            return self._stop(Phase.NO_TARGET, "target_stale")
        if target.distance_m is None or target.bearing_rad is None:
            return self._stop(Phase.NO_TARGET, "target_incomplete")

        distance = target.distance_m
        bearing = target.bearing_rad
        # Protection uses the unsmoothed observation: interpolation must not
        # be able to pull a close or discontinuous target back out of range.
        raw_distance = target.raw_distance_m if target.raw_distance_m is not None else distance
        raw_bearing = target.raw_bearing_rad if target.raw_bearing_rad is not None else bearing
        raw_x = target.raw_x if target.raw_x is not None else target.x
        if not all(
            value is not None and math.isfinite(value)
            for value in (distance, bearing, raw_distance, raw_bearing)
        ) or (raw_x is not None and not math.isfinite(raw_x)):
            return self._stop(Phase.NO_TARGET, "non_finite_target")

        bearing_deg = math.degrees(bearing)
        raw_bearing_deg = math.degrees(raw_bearing)

        if raw_distance < config.proximity_stop_m:
            return self._stop(Phase.TOO_CLOSE, "proximity_protection")
        behind_limit = min(config.behind_threshold_deg, 90.0)
        if (raw_x is not None and raw_x <= 0.0) or abs(raw_bearing_deg) >= behind_limit - 1e-9:
            return self._stop(Phase.BEHIND, "target_behind")

        if not self._turning:
            if abs(bearing_deg) > config.turn_first_threshold_deg:
                self._turning = True
        elif abs(bearing_deg) < config.turn_first_threshold_deg - config.turn_threshold_hysteresis_deg:
            self._turning = False

        if self._turning:
            if abs(bearing_deg) <= config.angular_deadband_deg:
                wz_target = 0.0
            else:
                wz_target = _clamp(config.kp_bearing_per_rad * bearing, config.max_angular_rps)
            wz = _ramp(self._previous_wz, wz_target, config.max_angular_accel_rps2 * self._dt)
            self._previous_vx = 0.0
            self._previous_wz = wz
            if not math.isfinite(wz):
                return self._stop(Phase.NO_TARGET, "non_finite_output")
            return PlannedVelocity(
                vx=0.0,
                wz=wz,
                phase=Phase.ALIGN,
                reason="turn_before_advance",
                blocked=("shadow_mode",),
            )

        error = distance - (config.follow_distance_m + config.distance_deadband_m)
        vx_target = 0.0 if error <= 0.0 else min(config.kp_distance_per_m * error, config.max_linear_mps)
        if abs(bearing_deg) <= config.angular_deadband_deg:
            wz_target = 0.0
        else:
            wz_target = _clamp(config.kp_bearing_per_rad * bearing, config.max_angular_rps)

        vx = _ramp(self._previous_vx, vx_target, config.max_linear_accel_mps2 * self._dt)
        wz = _ramp(self._previous_wz, wz_target, config.max_angular_accel_rps2 * self._dt)
        if not (math.isfinite(vx) and math.isfinite(wz)):
            return self._stop(Phase.NO_TARGET, "non_finite_output")
        self._previous_vx = vx
        self._previous_wz = wz
        advancing = vx > 1e-4
        return PlannedVelocity(
            vx=vx,
            wz=wz,
            phase=Phase.ADVANCE if advancing else Phase.HOLD,
            reason="advance" if advancing else "hold_distance",
            blocked=("shadow_mode",),
        )

    def _stop(self, phase: Phase, reason: str) -> PlannedVelocity:
        self._previous_vx = 0.0
        self._previous_wz = 0.0
        self._turning = False
        blocked = ("shadow_mode",) if reason == "shadow_mode" else ("shadow_mode", reason)
        return PlannedVelocity(vx=0.0, wz=0.0, phase=phase, reason=reason, blocked=blocked)
