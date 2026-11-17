"""Fail-closed execution policy, independent of ROS and network IO."""
from __future__ import annotations

import math
from dataclasses import dataclass
from .transport import RobotState


@dataclass(frozen=True)
class Proposal:
    vx: float
    wz: float
    received_at: float
    target_at: float
    valid: bool
    calibrated: bool


def attenuate(raw: float, safe: float) -> float:
    """A monitor may only reduce magnitude, never reverse or create motion."""
    if not math.isfinite(raw) or not math.isfinite(safe) or raw * safe <= 0:
        return 0.0
    return math.copysign(min(abs(raw), abs(safe)), raw)


class ExecutionGate:
    def __init__(self, *, enabled=False, exclusive=False, stop_verified=False,
                 max_vx=0.25, max_wz=0.25, native=False):
        self.enabled, self.exclusive, self.stop_verified = enabled, exclusive, stop_verified
        self.max_vx, self.max_wz = max_vx, max_wz
        self.native = native
        if not (0 < max_vx <= 0.3 and 0 < max_wz <= 0.3):
            raise ValueError("commissioning limits must not exceed 0.3")
        self.armed = False
        self.epoch = None
        self.arm_until = -math.inf
        self.reason = "disarmed"
        self.previous = (0.0, 0.0)
        self.last_at = None

    def arm(self, now, until, state, proposal, monitor_ok):
        if (not self.enabled or not self.exclusive or not self.stop_verified
                or not state.ready(now, native=self.native) or not self._valid_proposal(proposal, now)
                or not monitor_ok or not 0 < until - now <= 60):
            self.disarm("arm_preflight_failed")
            return False
        self.epoch = state.fault_epoch
        self.arm_until = until
        self.armed = True
        self.reason = "armed"
        return True

    def disarm(self, reason="disarmed"):
        self.armed = False
        self.reason = reason
        self.previous = (0.0, 0.0)
        self.last_at = None

    @staticmethod
    def _valid_proposal(p, now):
        return (p is not None and p.valid and p.calibrated
                and all(math.isfinite(v) for v in (p.vx, p.wz, p.received_at, p.target_at))
                and p.vx >= 0 and 0 <= now - p.received_at <= 0.2
                and 0 <= now - p.target_at <= 0.3)

    def decide(self, now, state: RobotState, proposal, safe, monitor_ok):
        if not self.armed:
            return 0.0, 0.0
        if not self.enabled or not self.exclusive or not self.stop_verified:
            self.disarm("execution_disabled")
        elif now >= self.arm_until:
            self.disarm("arm_expired")
        elif not state.ready(now, native=self.native) or state.fault_epoch != self.epoch:
            self.disarm("robot_state_lost")
        elif not monitor_ok or safe is None or not 0 <= now - safe[2] <= 0.2:
            self.disarm("native_avoidance_lost" if self.native else "collision_monitor_lost")
        if not self.armed:
            return 0.0, 0.0
        if not self._valid_proposal(proposal, now):
            self.reason = "target_unavailable"
            self.previous = (0.0, 0.0)
            self.last_at = now
            return 0.0, 0.0
        if not all(math.isfinite(v) for v in safe[:2]):
            self.disarm("invalid_filtered_command")
            return 0.0, 0.0
        vx = attenuate(min(self.max_vx, proposal.vx), safe[0])
        wz = attenuate(max(-self.max_wz, min(self.max_wz, proposal.wz)), safe[1])
        # Re-arming and obstacle release must start at low speed even when the
        # upstream observer has already ramped its candidate to the limit.
        dt = 0.05 if self.last_at is None else max(0.0, min(0.1, now - self.last_at))
        def increase_only(old, value, step):
            if old * value <= 0:
                old = 0.0
            return math.copysign(min(abs(value), abs(old) + step), value)
        vx = increase_only(self.previous[0], vx, 0.2 * dt)
        wz = increase_only(self.previous[1], wz, 0.3 * dt)
        self.previous, self.last_at = (vx, wz), now
        self.reason = "following" if vx or wz else "holding"
        return vx, wz
