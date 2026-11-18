"""Heading-measured rear turnaround with stable front alignment and no forward output."""
import math
from statistics import median

REAR_FAST_FRACTION = .9
REAR_SLOW_FRACTION = .7
REAR_SLOW_AT_DEG = 150.


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


class RearTurn:
    def __init__(self):
        self.reset()

    def reset(self):
        self.detail = None
        self.last_yaw = None
        self.progress = 0.
        self.direction = 1.
        self.progress_at = None
        self.checkpoint = 0.
        self.windows = {}
        self.alignment = False
        self.align_travel = 0.
        self.command_direction = 0.
        self.command_progress = 0.
        self.angle_samples = []
        self.aligned_hold = False

    @staticmethod
    def geometry(context):
        return (context.get("phase") in ("rear", "ambiguous", "front", "front_candidate")
                and all(finite(context.get(k)) and .5 < context[k]
                        for k in ("A_distance_m", "B_distance_m")))

    def stable(self, key, context, duration):
        """Only advancing target pairs can satisfy a confirmation window."""
        pair = context.get("pair_at")
        if not finite(pair):
            self.windows.pop(key, None)
            return False
        start, previous, count = self.windows.get(key, (pair, pair, 1))
        if pair > previous:
            previous, count = pair, count + 1
        elif pair < previous:
            start, previous, count = pair, pair, 1
        self.windows[key] = (start, previous, count)
        return pair-start >= duration and count >= 3

    def command(self, now, value, delta):
        # Evaluate the response to the previous command, including signed corrections.
        if self.command_direction:
            self.command_progress += delta*self.command_direction
            if self.command_progress < -.15:
                return True, 0., "test_rear_turn_wrong_direction", True
            if self.command_progress-self.checkpoint >= .02:
                self.progress_at, self.checkpoint = now, self.command_progress
            self.detail["no_progress_s"] = max(0., now-self.progress_at)
            if value and now-self.progress_at > 3.:
                return True, 0., "test_rear_turn_stalled", True
        direction = math.copysign(1., value) if value else 0.
        if direction != self.command_direction:
            self.progress_at, self.checkpoint = now, 0.
            self.command_progress = 0.
        self.command_direction = direction
        return True, value, "test_rear_aligning" if self.alignment else "test_rear_turning", False

    def step(self, now, yaw, context, reason):
        """Return handled, yaw fraction, reason, latched fault."""
        phase = context.get("phase")
        good = self.geometry(context)
        def angle_valid(name):
            return (finite(context.get(name+"_azimuth_deg"))
                    and abs(context[name+"_azimuth_deg"]) <= 180
                    and finite(context.get(name+"_elevation_deg"))
                    and abs(context[name+"_elevation_deg"]) <= 60)
        pair = context.get("pair_at")
        fresh_pair = finite(pair) and 0 <= now-pair <= .3
        allowed = good and fresh_pair and (angle_valid("A") or angle_valid("B")) and reason in (
            None, "test_target_behind", "test_front_rear_ambiguous", "test_front_rear_settling",
            "test_target_outside_corridor", "test_target_settling")
        front = (allowed and phase == "front" and reason is None and angle_valid("B")
                 and abs(context["B_azimuth_deg"]) <= 90)
        if self.detail is None:
            if phase != "rear" or not good:
                self.windows.clear()
                return False, 0., None, False
            if not finite(yaw):
                return True, 0., "test_heading_invalid", True
            if not angle_valid("A"):
                self.windows.clear()
                return True, 0., "test_rear_geometry_invalid", False
            if not allowed:
                self.windows.clear()
                return True, 0., reason or "test_front_rear_unavailable", False
            if not self.stable("rear", context, .6):
                return True, 0., "test_rear_turn_settling", False
            self.direction = -1. if context["A_azimuth_deg"] > 0 else 1.
            self.last_yaw, self.progress_at = yaw, now
            self.detail = {"phase": "turning", "target_deg": 180., "progress_deg": 0.,
                           "direction": "left" if self.direction > 0 else "right",
                           "no_progress_s": 0., "alignment_travel_deg": 0.}
        if not finite(yaw):
            return True, 0., "test_heading_invalid", True
        delta = (yaw-self.last_yaw+math.pi) % (2*math.pi)-math.pi
        self.last_yaw = yaw
        if abs(delta) > math.pi/2:
            return True, 0., "test_heading_jump", True
        self.progress += delta*self.direction
        if self.alignment:
            self.align_travel += abs(delta)
        self.detail.update(progress_deg=math.degrees(self.progress),
                           remaining_deg=max(0., 180.-math.degrees(self.progress)),
                           alignment_travel_deg=math.degrees(self.align_travel))
        # Uncalibrated front range/angle can look aligned near 98 degrees.
        # Only measured heading may finish the half turn; B aligns afterwards.
        if not self.alignment and self.progress >= math.pi-math.radians(3):
            self.alignment = True
            self.detail["completion_basis"] = "heading_limit"
            self.detail["phase"] = "aligning" if front else "await_front"
            self.command_direction = 0.
            self.command_progress = self.checkpoint = 0.
            self.progress_at = now
        if self.alignment:
            if self.align_travel > math.pi/2:
                return True, 0., "test_rear_alignment_limit", True
            allowed = front
        if not allowed:
            self.detail["phase"] = "await_front" if self.alignment else "paused"
            self.windows.pop("resume", None)
            self.windows.pop("aligned", None)
            self.angle_samples.clear()
            self.aligned_hold = False
            self.command_direction = 0.
            self.progress_at = now
            return True, 0., ("test_rear_turn_await_front" if self.alignment
                             else reason or "test_rear_geometry_invalid"), False
        if self.detail["phase"] in ("paused", "await_front"):
            if not self.stable("resume", context, .6):
                return True, 0., "test_rear_turn_settling", False
            self.detail["phase"] = "aligning" if self.alignment else "turning"
            self.progress_at, self.checkpoint = now, 0.
            self.command_progress = 0.
        if self.alignment:
            self.detail["phase"] = "aligning"
            raw_bearing = context["B_azimuth_deg"]
            self.angle_samples = [(at, angle) for at, angle in self.angle_samples if 0 <= pair-at <= .4]
            if not self.angle_samples or pair > self.angle_samples[-1][0]:
                self.angle_samples.append((pair, raw_bearing))
                self.angle_samples = self.angle_samples[-5:]
            # Stop immediately upon entering the raw deadband, while fresh
            # samples establish whether alignment is sustained. Never let an
            # old median mask a fresh departure beyond the release window.
            bearing = median(angle for at, angle in self.angle_samples)
            if abs(raw_bearing) <= 5:
                self.aligned_hold = True
            elif abs(raw_bearing) > 10:
                self.aligned_hold = False
            held = self.aligned_hold and abs(bearing) <= 10
            self.detail.update(front_bearing_deg=raw_bearing, filtered_bearing_deg=bearing,
                               alignment_hold=held, alignment_entry_deg=5., alignment_release_deg=10.)
            if held or abs(raw_bearing) <= 5:
                result = self.command(now, 0., delta)
                if result[3]:
                    return result
                if held and len(self.angle_samples) >= 3 and self.stable("aligned", context, .3):
                    self.detail["phase"] = "complete"
                    return True, 0., "test_rear_turn_complete", False
                if not held:
                    self.windows.pop("aligned", None)
                return True, 0., "test_rear_alignment_settling", False
            self.windows.pop("aligned", None)
            # Reversal needs three fresh samples agreeing in sign. A single
            # spike cannot reverse a 50% turn immediately.
            direction = math.copysign(1., bearing)
            agreeing = len(self.angle_samples) >= 3 and all(
                angle*direction > 5 for _, angle in self.angle_samples[-3:])
            if not agreeing:
                result = self.command(now, 0., delta)
                if result[3]:
                    return result
                return True, 0., "test_rear_angle_settling", False
            return self.command(now, .5*direction, delta)
        fraction = REAR_FAST_FRACTION if self.progress < math.radians(REAR_SLOW_AT_DEG) else REAR_SLOW_FRACTION
        self.detail.update(yaw_fraction=fraction*self.direction,
                           speed_phase="fast" if fraction == REAR_FAST_FRACTION else "approach")
        return self.command(now, fraction*self.direction, delta)
