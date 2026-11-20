"""Locally supervised dual-station following in axis fractions, without claiming calibration.

Bearing is front=0, left positive, right negative (confirmed on site).
Raw axis commissioning remains separate from calibrated SI execution.
"""
import math
from .approach_turn import ApproachTurn, YAW_RATIO
from .rear_turn import RearTurn, REAR_FAST_FRACTION, finite
from .side_search import SideSearch
from .turn_forward import turn_forward_fraction, TURN_FORWARD_FRACTION
from .adaptive_forward import AdaptiveForward, MAX_FORWARD_FRACTION, MIN_MOVING_FORWARD_FRACTION
from .proximity import APPROACH_CAP_M, PROXIMITY_RELEASE_M, PROXIMITY_WALK_AWAY_M, brake_distance_m

TEST_DURATION_S = None
TEST_MAX_YAW_FRACTION = max(YAW_RATIO, REAR_FAST_FRACTION)
# Signed bearing validity, not permission to drive toward a rear/side target.
TEST_MAX_BEARING_DEG = 180
# m20s_approach/config/M20.yaml: rotate_speed_tatio=0.5.
TARGET_WAIT_REASONS = frozenset((
    "test_tag_unavailable", "test_target_outside_corridor", "test_target_settling",
    "test_range_jump", "test_range_reacquiring", "test_front_rear_unavailable",
    "test_front_rear_desync", "test_front_rear_range_jump", "test_target_behind",
    "test_front_rear_ambiguous", "test_front_rear_settling"))


def reference_yaw_fraction(bearing_deg):
    """Same signed normalized ratio as approach turn_a_angle_rad, no timed loop."""
    return max(-1.0, min(1.0, YAW_RATIO if bearing_deg > 0 else -YAW_RATIO))


def velocity_feedback_valid(state):
    return all(type(v) in (int, float) and math.isfinite(v)
               for v in (state.vx, state.vy, state.wz))


def robot_blocker(state, now, follow_mode=2, follow_gait=0x1001):
    if not state.ready(now, native=True, follow_mode=follow_mode, follow_gait=follow_gait) or not 0 <= now-state.motion_at <= .3:
        return "test_robot_not_ready"
    # Commissioning has no measured-speed magnitude or stationarity gate.
    if not velocity_feedback_valid(state):
        return "test_velocity_invalid"
    return None


class StraightTest:
    duration = TEST_DURATION_S
    stop_distance_m = .5

    max_fraction = MAX_FORWARD_FRACTION
    max_yaw_fraction = TEST_MAX_YAW_FRACTION

    def __init__(self, anchor_id, tag_id):
        self.anchor_id, self.tag_id = anchor_id, tag_id
        self.follow_mode = 2
        self.follow_gait = 0x1001
        self.active = False
        self.confirmed_until = -math.inf
        self.until = -math.inf
        self.heartbeat_at = -math.inf
        self.epoch = None
        self.reason = "test_not_started"
        self.fraction = 0.0
        self.yaw_fraction = 0.0
        self.bearing_deg = None
        self.turn_first = False
        self.last_at = None
        self.stable_since = None
        self.previous_sample = None
        self.range_since = None
        self.range_candidate = None
        self.range_samples = 0
        self.range_detail = None
        self.target_wait_since = None
        self.target_wait_reason = None
        self.turn = ApproachTurn()
        self.rear_turn = RearTurn()
        self.side_search = SideSearch()
        self.last_side_search = None
        self.last_rear_turn = None
        self.direction_context = None
        self.forward = AdaptiveForward()
        self.target_sample_at = None
        self.target_sequence = None
        self.elevation_deg = None
        self.trusted_sample = None
        self.recovery_first = self.recovery_previous = None
        self.recovery_count = 0
        self.wait_started_at = None
        self.trusted_bearing = None
        self.align_before_forward = False
        self.confirmed_fraction = 0.0
        self.confirmed_fraction_at = None
        self.proximity_context = None
        self.braking = False
        self.brake_detail = None

    def confirm(self, now):
        self.stop("test_prepared")
        self.last_rear_turn = None
        self.last_side_search = None
        self.range_detail = None
        self.confirmed_until = now + 60.0

    def target(self, anchor, now):
        trusted = self.trusted_sample
        if anchor and (anchor.get("tag_id") not in (None, self.tag_id)
                       or anchor.get("anchor_id") not in (None, self.anchor_id)):
            self.trusted_sample = trusted = None
        recovering = (self.active and trusted is not None and 0 <= now-trusted[0] <= .8)
        if recovering and self.previous_sample is None:
            self.previous_sample = trusted
        reason, distance = self._target(anchor, now)
        if recovering and reason == "test_target_settling":
            at = self.target_sample_at
            if at is not None and (self.recovery_previous is None or at > self.recovery_previous):
                if self.recovery_first is None:
                    self.recovery_first = at
                self.recovery_previous = at
                self.recovery_count += 1
            if (self.recovery_count >= 3 and self.recovery_previous-self.recovery_first >= .15
                    and abs(distance-trusted[1]) <= .15+1.5*(at-trusted[0])
                    and self.trusted_bearing is not None
                    and abs(self.bearing_deg-self.trusted_bearing) <= 20):
                self.stable_since = now-.6
                reason = None
        if reason is None:
            self.trusted_sample = self.previous_sample
            self.trusted_bearing = self.bearing_deg
            self.recovery_first = self.recovery_previous = None
            self.recovery_count = 0
        elif reason != "test_target_settling":
            self.recovery_first = self.recovery_previous = None
            self.recovery_count = 0
        return reason, distance

    def _target(self, anchor, now):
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
            self.range_since = self.range_candidate = None
            return "test_tag_unavailable", None
        if not (abs(az) <= TEST_MAX_BEARING_DEG and abs(el) <= 60 and d > 0):
            self.stable_since = self.previous_sample = None
            self.range_since = self.range_candidate = None
            return "test_target_outside_corridor", d
        if d < .5:
            if not self.active:
                self.stable_since = self.previous_sample = None
                self.range_since = self.range_candidate = None
                return "test_target_outside_corridor", d
            # While already following, keep tracking history across a proximity
            # pause so stepping back out does not incur a fresh settling delay.
            sample_at = now-age/1000
            sequence = a.get("sequence_id")
            if sequence is None or sequence != self.target_sequence or self.target_sample_at is None:
                self.target_sample_at = sample_at
                self.target_sequence = sequence
            self.elevation_deg = el
            self.bearing_deg = az
            if self.previous_sample is None or sample_at > self.previous_sample[0]:
                self.previous_sample = (sample_at, d)
            return None, d
        sample_at = now-age/1000
        sequence = a.get("sequence_id")
        if sequence is None or sequence != self.target_sequence or self.target_sample_at is None:
            self.target_sample_at = sample_at
            self.target_sequence = sequence
        self.elevation_deg = el
        previous = self.previous_sample
        if self.range_since is not None:
            # No old target is used for motion while validating a new range.
            if now-self.range_since >= .6:
                self.range_detail["phase"] = "failed"
                self.range_since = self.range_candidate = None
                self.stable_since = self.previous_sample = None
                return "test_range_jump", d
            candidate = self.range_candidate
            seq = a.get("sequence_id")
            if sample_at > candidate[0] and (seq is None or seq != candidate[2]):
                if abs(d-candidate[1]) > .15 + 1.5*(sample_at-candidate[0]):
                    self.range_detail["stable_since"] = sample_at
                    self.range_samples = 0
                self.range_samples += 1
                self.range_candidate = (sample_at, d, seq)
            self.range_detail.update(candidate_m=d, samples=self.range_samples)
            # A single outlier returning to the last trusted range can recover
            # faster than a sustained range change, still with three fresh samples.
            returned = previous is not None and 0 <= sample_at-previous[0] <= .5 and abs(d-previous[1]) <= .15
            required = .1 if returned else .2
            self.range_detail.update(required_stable_s=required,
                                     recovery="returned_to_range" if returned else "new_range")
            if self.range_samples < 3 or sample_at-self.range_detail["stable_since"]+1e-9 < required:
                return "test_range_reacquiring", d
            self.range_detail["phase"] = "recovered"
            self.range_since = self.range_candidate = None
            self.previous_sample = (sample_at, d)
            self.stable_since = now-.6
            self.bearing_deg = az
            return None, d
        elif previous and sample_at > previous[0] and abs(d-previous[1]) > .35 + 1.5*(sample_at-previous[0]):
            self.range_detail = {"phase": "paused" if self.active else "rejected",
                "previous_m": previous[1], "current_m": d,
                "delta_m": abs(d-previous[1]), "interval_s": sample_at-previous[0],
                "threshold_m": .35 + 1.5*(sample_at-previous[0]),
                "stable_since": sample_at, "samples": 1, "candidate_m": d}
            self.stable_since = None
            if self.active:
                self.range_since = now
                self.range_candidate = (sample_at, d, a.get("sequence_id"))
                self.range_samples = 1
                return "test_range_reacquiring", d
            self.previous_sample = None
            return "test_range_jump", d
        elif previous is None or sample_at > previous[0]:
            self.previous_sample = (sample_at, d)
        self.bearing_deg = az
        if self.stable_since is None:
            self.stable_since = now
        if now-self.stable_since < .6:
            return "test_target_settling", d
        return None, d

    def acquisition_ready(self, now, reason):
        """A fresh dual-station direction may start alignment from any side.

        The normal acquisition timer still confirms advancing pairs. Ambiguous
        range ordering needs a lateral signed bearing, never an arbitrary turn.
        """
        c = self.direction_context or {}
        if (c.get("degraded") or not finite(c.get("pair_at"))
                or not 0 <= now-c["pair_at"] <= .3
                or not all(finite(c.get(k)) and c[k] > .5
                           for k in ("A_distance_m", "B_distance_m"))):
            return False
        phase = c.get("phase")
        if phase == "front" and reason is None:
            station = "B"
        elif phase == "rear" and reason == "test_target_behind":
            station = "A"
        elif phase == "ambiguous" and reason == "test_front_rear_ambiguous":
            station = "B"
            if not finite(c.get("B_azimuth_deg")) or abs(c["B_azimuth_deg"]) < 20:
                return False
        else:
            return False
        az, el = c.get(station+"_azimuth_deg"), c.get(station+"_elevation_deg")
        return finite(az) and abs(az) <= 180 and finite(el) and abs(el) <= 60

    def blockers(self, now, state, target_reason, allowed):
        reasons = []
        if not allowed:
            reasons.append("test_disabled")
        if not self.active and now >= self.confirmed_until:
            reasons.append("test_confirmation_required")
        reason = robot_blocker(state, now, self.follow_mode, self.follow_gait)
        if reason:
            reasons.append(reason)
        if target_reason and not self.acquisition_ready(now, target_reason):
            reasons.append(target_reason)
        return reasons

    def start(self, now, state, blockers):
        if self.active:
            return False, "test_already_active"
        if blockers:
            return False, blockers[0]
        self.active = True
        self.until = None
        self.heartbeat_at = now
        self.forward.reset()
        self.epoch = state.fault_epoch
        self.last_at = now
        self.reason = "test_started"
        c = self.direction_context or {}
        az = c.get("B_azimuth_deg")
        self.align_before_forward = (c.get("phase") == "ambiguous"
                                     or (finite(az) and abs(az) >= 50))
        return True, self.reason

    def heartbeat(self, now):
        if not self.active:
            return False
        self.heartbeat_at = now
        return True

    def stop(self, reason="operator_disarmed"):
        self.trusted_sample = None
        self.trusted_bearing = None
        self.recovery_first = self.recovery_previous = None
        self.recovery_count = 0
        self.wait_started_at = None
        self.forward.reset()
        if self.side_search.detail is not None:
            self.last_side_search = {**self.side_search.detail, "stop_reason": reason}
        self.side_search.reset()
        if self.rear_turn.detail is not None:
            self.last_rear_turn = {**self.rear_turn.detail, "stop_reason": reason}
        self.turn.reset()
        self.rear_turn.reset()
        self.active = False
        self.fraction = 0.0
        self.yaw_fraction = 0.0
        self.confirmed_fraction = 0.0
        self.confirmed_fraction_at = None
        self.braking = False
        self.brake_detail = None
        self.turn_first = False
        self.align_before_forward = False
        self.last_at = None
        self.reason = reason
        self.range_since = self.range_candidate = None
        self.target_wait_since = None
        self.target_wait_reason = None

    def step(self, now, state, target_reason, distance, allowed, sender_fault=False):
        if not self.active:
            return 0.0
        blockers = self.blockers(now, state,
            None if target_reason in TARGET_WAIT_REASONS else target_reason, allowed)
        reason = ("test_robot_state_lost" if state.fault_epoch != self.epoch or sender_fault else
                  blockers[0] if blockers else None)
        if reason:
            self.stop(reason)
            return 0.0
        # Unified proximity gate runs BEFORE side_search, rear_turn, and forward
        # motion so ultra-close targets (even with range_valid=False) zero both
        # translation and rotation and never trigger blind search.
        proximity_active = bool((self.proximity_context or {}).get("active"))
        if proximity_active or (type(distance) in (int, float) and math.isfinite(distance)
                                and distance <= self.stop_distance_m):
            self.forward.reset()
            self.turn.reset()
            if self.side_search.detail is not None:
                self.last_side_search = {**self.side_search.detail, "stop_reason": "test_distance_stop"}
            self.side_search.reset()
            if self.rear_turn.detail is not None:
                self.last_rear_turn = {**self.rear_turn.detail, "stop_reason": "test_distance_stop"}
            self.rear_turn.reset()
            self.confirmed_fraction = 0.0
            self.confirmed_fraction_at = None
            self.braking = False
            self.brake_detail = {"active": False, "brake_distance_m": brake_distance_m(state.vx),
                                 "distance_m": distance, "vx_mps": state.vx}
            self.fraction = self.yaw_fraction = 0.0
            self.turn_first = False
            self.target_wait_since = None
            self.target_wait_reason = None
            self.wait_started_at = None
            self.last_at = now
            self.reason = "test_distance_stop"
            return 0.0
        if self.direction_context is not None:
            # Rear turns own the controller once started. A fresh rear detection
            # cancels side search and must pass the existing rear stability gate.
            if self.rear_turn.detail is not None or self.direction_context.get("phase") == "rear":
                if self.side_search.detail is not None:
                    self.last_side_search = {**self.side_search.detail, "stop_reason": "test_side_target_rear"}
                self.side_search.reset()
            else:
                handled, yaw, side_reason, fault = self.side_search.step(
                    now, state.yaw, self.direction_context, target_reason,
                    align_required=self.align_before_forward)
                if handled:
                    self.forward.reset()
                    self.turn.reset()
                    self.confirmed_fraction = 0.0
                    self.confirmed_fraction_at = None
                    self.braking = False
                    assist = turn_forward_fraction(
                        now, yaw, target_reason, self.direction_context, self.target_sample_at)
                    if self.align_before_forward:
                        assist = 0.
                    self.fraction, self.yaw_fraction = assist, yaw
                    if self.side_search.detail is not None:
                        self.side_search.detail["forward_assist_fraction"] = assist
                    self.last_at = now
                    self.reason = side_reason
                    self.target_wait_reason = side_reason if not yaw else None
                    if fault:
                        self.stop(side_reason)
                    elif side_reason == "test_side_search_complete":
                        self.last_side_search = {**self.side_search.detail, "stop_reason": side_reason}
                        self.side_search.reset()
                        self.align_before_forward = False
                    return self.fraction
            handled, yaw, rear_reason, fault = self.rear_turn.step(
                now, state.yaw, self.direction_context, target_reason)
            if handled:
                self.forward.reset()
                self.turn.reset()
                self.confirmed_fraction = 0.0
                self.confirmed_fraction_at = None
                self.braking = False
                self.fraction, self.yaw_fraction = 0., yaw
                self.last_at = now
                self.reason = rear_reason
                self.target_wait_reason = rear_reason if not yaw else None
                if fault:
                    self.stop(rear_reason)
                elif rear_reason == "test_rear_turn_complete":
                    self.last_rear_turn = {**self.rear_turn.detail, "stop_reason": rear_reason}
                    self.rear_turn.reset()
                    self.align_before_forward = False
                return 0.
        if (target_reason in TARGET_WAIT_REASONS
                or type(distance) not in (int, float) or not math.isfinite(distance)
                or type(self.bearing_deg) not in (int, float) or not math.isfinite(self.bearing_deg)
                or abs(self.bearing_deg) > 90 or self.align_before_forward):
            if self.wait_started_at is None:
                self.wait_started_at = now
            if now-self.wait_started_at > .25:
                self.forward.reset()
            self.fraction = self.yaw_fraction = 0.0
            self.braking = False
            self.turn.reset()
            self.turn_first = False
            self.last_at = now
            if self.target_wait_since is None:
                self.target_wait_since = now
            self.target_wait_reason = target_reason or "test_tag_unavailable"
            self.reason = "test_waiting_target"
            return 0.0
        self.target_wait_since = None
        self.target_wait_reason = None
        self.wait_started_at = None
        angle = self.bearing_deg
        self.turn_first = False
        if distance <= self.stop_distance_m:
            self.forward.reset()
            self.turn.reset()
            self.confirmed_fraction = 0.0
            self.confirmed_fraction_at = None
            self.fraction = self.yaw_fraction = 0.0
            self.last_at = now
            self.reason = "test_distance_stop"
            return 0.0
        turning, desired_yaw = self.turn.step(now, angle, state)
        desired = self.forward.step(now, self.target_sample_at, distance, angle,
                                    self.elevation_deg, state)
        brake_m = brake_distance_m(state.vx)
        if distance <= brake_m and (self.fraction > 0. or state.vx > .15 or self.braking):
            self.braking = True
        elif self.braking:
            radial = self.forward.detail.get("radial_speed_mps")
            walking_away = (distance >= PROXIMITY_WALK_AWAY_M and state.vx <= .10
                            and type(radial) in (int, float) and math.isfinite(radial)
                            and radial >= .25)
            if distance >= PROXIMITY_RELEASE_M or walking_away:
                self.braking = False
        self.brake_detail = {"active": self.braking, "brake_distance_m": brake_m,
                             "distance_m": distance, "vx_mps": state.vx}
        if self.braking:
            self.forward.integral = 0.0
            self.confirmed_fraction = 0.0
            self.confirmed_fraction_at = None
            self.fraction = 0.0
            self.yaw_fraction = desired_yaw
            self.last_at = now
            self.reason = "test_turn_segment" if turning else "test_distance_brake"
            return 0.0
        assist = turn_forward_fraction(
            now, desired_yaw, target_reason, self.direction_context, self.target_sample_at)
        if self.turn.detail is not None:
            self.turn.detail["forward_assist_fraction"] = assist
        desired = max(desired, assist)
        if distance < APPROACH_CAP_M:
            desired = min(desired, MIN_MOVING_FORWARD_FRACTION)
        previous_output = self.fraction
        dt = max(0.0, min(.1, now-self.last_at))
        if not assist and desired == 0. and self.fraction <= TURN_FORWARD_FRACTION:
            # Remove the small assist immediately when its permission expires.
            self.fraction = 0.
        elif desired >= MIN_MOVING_FORWARD_FRACTION and self.fraction < MIN_MOVING_FORWARD_FRACTION:
            self.fraction = MIN_MOVING_FORWARD_FRACTION
        else:
            self.fraction = max(desired, self.fraction-.5*dt) if desired < self.fraction else min(desired, self.fraction+.2*dt)
        if distance < APPROACH_CAP_M:
            self.fraction = min(self.fraction, MIN_MOVING_FORWARD_FRACTION)
        if (self.direction_context or {}).get("degraded"):
            # Never accelerate beyond 45% or launch from rest on one station,
            # but do not latch at zero after a brief single-tick wait when a
            # confirmed dual-station forward command was active within 1s.
            recent_confirmed = (self.confirmed_fraction
                                if self.confirmed_fraction_at is not None
                                and 0 <= now-self.confirmed_fraction_at <= 1.0 else 0.0)
            self.fraction = min(self.fraction, .45, max(previous_output, recent_confirmed))
        else:
            self.confirmed_fraction = self.fraction
            self.confirmed_fraction_at = now
        self.yaw_fraction = desired_yaw
        self.last_at = now
        self.reason = ("test_turn_segment" if turning else
                       "test_following" if self.fraction else "test_speed_waiting")
        return self.fraction
