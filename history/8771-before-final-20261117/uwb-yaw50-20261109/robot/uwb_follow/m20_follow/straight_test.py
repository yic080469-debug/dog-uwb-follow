"""Bounded B-only commissioning in axis fractions, without claiming calibration.

Bearing is front=0, left positive, right negative (confirmed on site).
Raw axis commissioning remains separate from calibrated SI execution.
"""
import math

TEST_DURATION_S = 60.0
TEST_MAX_YAW_FRACTION = .5


def robot_blocker(state, now, *, stationary=False):
    if not state.ready(now, native=True) or not 0 <= now-state.motion_at <= .3:
        return "test_robot_not_ready"
    limits = (.03, .03, .03) if stationary else (.3, .08, .3)
    if any(type(v) not in (int, float) or not math.isfinite(v) or abs(v) > limit
           for v, limit in zip((state.vx, state.vy, state.wz), limits)):
        return "test_speed_guard"
    if stationary and (state.stationary_since is None or now-state.stationary_since < .6):
        return "robot_not_stationary"
    return None


class StraightTest:
    duration = TEST_DURATION_S
    heartbeat_timeout = .8
    max_fraction = .3
    max_yaw_fraction = TEST_MAX_YAW_FRACTION
    follow_distance = 1.5

    def __init__(self, anchor_id, tag_id):
        self.anchor_id, self.tag_id = anchor_id, tag_id
        self.active = False
        self.confirmed_until = -math.inf
        self.until = -math.inf
        self.heartbeat_at = -math.inf
        self.heartbeat_seen = False
        self.epoch = None
        self.reason = "test_not_started"
        self.fraction = 0.0
        self.yaw_fraction = 0.0
        self.bearing_deg = None
        self.turn_first = False
        self.last_at = None
        self.stable_since = None
        self.previous_sample = None

    def confirm(self, now):
        self.stop("test_prepared")
        self.confirmed_until = now + 60.0

    def target(self, anchor, now):
        """Check accepted target data, not just UART heartbeat or a raw frame."""
        a = anchor or {}
        adjusted = a.get("reference_adjusted") or {}
        age = a.get("data_age_ms")
        raw_age = a.get("raw_age_ms")
        good = (self.anchor_id is not None and self.tag_id is not None
                and a.get("configured_anchor_id") == a.get("anchor_id") == self.anchor_id
                and a.get("tag_id") == self.tag_id and a.get("reader_alive") is True
                and not a.get("reader_error") and not a.get("reject_reason")
                and a.get("reacquire_remaining") == 0
                and all(type(v) in (int, float) and math.isfinite(v) and 0 <= v <= 300
                        for v in (age, raw_age))
                and adjusted.get("range_valid") is True)
        d, az, el = (adjusted.get(k) for k in ("distance_m", "azimuth_deg", "elevation_deg"))
        self.bearing_deg = None
        good = good and all(type(v) in (int, float) and math.isfinite(v) for v in (d, az, el))
        if not good:
            self.stable_since = self.previous_sample = None
            return "test_tag_unavailable", None
        if not (.5 <= d <= 4.0 and abs(az) <= 45 and abs(el) <= 60):
            self.stable_since = self.previous_sample = None
            return "test_target_outside_corridor", d
        sample_at = now-age/1000
        previous = self.previous_sample
        if previous and sample_at > previous[0] and abs(d-previous[1]) > .35 + 1.5*(sample_at-previous[0]):
            self.stable_since = self.previous_sample = None
            return "test_range_jump", d
        if previous is None or sample_at > previous[0]:
            self.previous_sample = (sample_at, d)
        self.bearing_deg = az
        if self.stable_since is None:
            self.stable_since = now
        if now-self.stable_since < .6:
            return "test_target_settling", d
        return None, d

    def blockers(self, now, state, target_reason, allowed):
        reasons = []
        if not allowed:
            reasons.append("test_disabled")
        if now >= self.confirmed_until:
            reasons.append("test_confirmation_required")
        reason = robot_blocker(state, now, stationary=not self.active)
        if reason:
            reasons.append(reason)
        if target_reason:
            reasons.append(target_reason)
        return reasons

    def start(self, now, state, blockers):
        if self.active:
            return False, "test_already_active"
        if blockers:
            return False, blockers[0]
        self.active = True
        self.until = now + self.duration
        self.confirmed_until = self.until
        self.heartbeat_at = now
        self.heartbeat_seen = False
        self.epoch = state.fault_epoch
        self.last_at = now
        self.reason = "test_started"
        return True, self.reason

    def heartbeat(self, now):
        if not self.active:
            return False
        if now >= self.until or now-self.heartbeat_at > self.heartbeat_timeout:
            self.stop("test_complete" if now >= self.until else "test_browser_lost")
            return False
        self.heartbeat_at = now
        self.heartbeat_seen = True
        return True

    def stop(self, reason="operator_disarmed"):
        self.active = False
        self.fraction = 0.0
        self.yaw_fraction = 0.0
        self.turn_first = False
        self.last_at = None
        self.reason = reason

    def step(self, now, state, target_reason, distance, allowed, sender_fault=False):
        if not self.active:
            return 0.0
        blockers = self.blockers(now, state, target_reason, allowed)
        reason = ("test_complete" if now >= self.until else
                  "test_browser_lost" if now-self.heartbeat_at > self.heartbeat_timeout else
                  "test_robot_state_lost" if state.fault_epoch != self.epoch or sender_fault else
                  blockers[0] if blockers else None)
        if reason:
            self.stop(reason)
            return 0.0
        if (type(distance) not in (int, float) or not math.isfinite(distance)
                or type(self.bearing_deg) not in (int, float) or not math.isfinite(self.bearing_deg)):
            self.stop("test_tag_unavailable")
            return 0.0
        angle = self.bearing_deg
        if abs(angle) >= 20:
            self.turn_first = True
        elif abs(angle) <= 12:
            self.turn_first = False
        # Positive body bearing maps to positive right-hand-rule M20S Yaw.
        desired_yaw = (math.copysign(self.max_yaw_fraction, angle)
                       if abs(angle) > 5 and distance > 1.0 and self.heartbeat_seen else 0.0)
        desired = (min(self.max_fraction, max(0.0, (distance-1.7)*.3))
                   if self.heartbeat_seen and not self.turn_first else 0.0)
        # Reduce forward output while aligning. No reverse and no lateral axis.
        desired *= max(0.0, 1-abs(angle)/20)
        dt = max(0.0, min(.1, now-self.last_at))
        self.fraction = min(desired, self.fraction + .2*dt)
        previous_yaw = self.yaw_fraction if self.yaw_fraction*desired_yaw > 0 else 0.0
        self.yaw_fraction = math.copysign(min(abs(desired_yaw), abs(previous_yaw)+.08*dt), desired_yaw)
        self.last_at = now
        self.reason = ("test_turning_first" if self.yaw_fraction and self.turn_first else
                       "test_aligning" if self.yaw_fraction else
                       "test_following" if self.fraction else "test_holding")
        return self.fraction
