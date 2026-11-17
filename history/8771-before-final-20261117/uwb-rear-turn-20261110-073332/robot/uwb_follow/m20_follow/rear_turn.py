"""A rear target triggers one heading-measured half turn, with no forward output."""
import math


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


class RearTurn:
    def __init__(self):
        self.reset()

    def reset(self):
        self.detail = None
        self.since = None
        self.previous_pair = None
        self.samples = 0
        self.last_yaw = None
        self.progress = 0.
        self.direction = 1.
        self.progress_at = None
        self.checkpoint = 0.
        self.resume_since = None

    @staticmethod
    def geometry(context):
        return (context.get("phase") in ("rear", "ambiguous", "front", "front_candidate")
                and all(finite(context.get(k)) and .5 < context[k] <= 4.
                        for k in ("A_distance_m", "B_distance_m")))

    def step(self, now, yaw, context, reason):
        """Return handled, yaw fraction, reason, latched fault."""
        phase = context.get("phase")
        good = self.geometry(context)
        # B can report an unusable front angle during a rear half turn.
        angle_valid = any(finite(context.get(k+"_azimuth_deg"))
                          and abs(context[k+"_azimuth_deg"]) <= 90
                          and finite(context.get(k+"_elevation_deg"))
                          and abs(context[k+"_elevation_deg"]) <= 60 for k in ("A", "B"))
        allowed = good and angle_valid and reason in (None, "test_target_behind", "test_front_rear_ambiguous",
            "test_front_rear_settling", "test_target_outside_corridor", "test_target_settling")
        if self.detail is None:
            if phase != "rear" or not good:
                self.since = self.previous_pair = None
                self.samples = 0
                return False, 0., None, False
            if not finite(yaw):
                return True, 0., "test_heading_invalid", True
            rear_az, rear_el = context.get("A_azimuth_deg"), context.get("A_elevation_deg")
            if not (finite(rear_az) and abs(rear_az) <= 90 and finite(rear_el) and abs(rear_el) <= 60):
                self.since = self.previous_pair = None
                self.samples = 0
                return True, 0., "test_rear_geometry_invalid", False
            pair = context.get("pair_at")
            if not finite(pair):
                return True, 0., "test_front_rear_unavailable", False
            if self.since is None:
                self.since, self.samples = pair, 1
            elif self.previous_pair is not None and pair > self.previous_pair:
                self.samples += 1
            self.previous_pair = pair
            if pair-self.since < .6 or self.samples < 3:
                return True, 0., "test_rear_turn_settling", False
            # Rear-local positive azimuth lies to body-right; exact rear chooses left.
            self.direction = -1. if rear_az > 0 else 1.
            self.progress = self.checkpoint = 0.
            self.last_yaw, self.progress_at = yaw, now
            self.detail = {"phase": "turning", "target_deg": 180., "progress_deg": 0.,
                           "direction": "left" if self.direction > 0 else "right"}
        if not finite(yaw):
            return True, 0., "test_heading_invalid", True
        if self.detail["phase"] == "await_front":
            if phase == "front" and reason is None:
                self.reset()
                return True, 0., "test_rear_turn_complete", False
            return True, 0., "test_rear_turn_await_front", False
        delta = (yaw-self.last_yaw+math.pi) % (2*math.pi)-math.pi
        self.last_yaw = yaw
        if abs(delta) > math.pi/2:
            return True, 0., "test_heading_jump", True
        self.progress += delta*self.direction
        self.detail["progress_deg"] = math.degrees(self.progress)
        if self.progress < -.15:
            return True, 0., "test_rear_turn_wrong_direction", True
        if self.progress >= math.pi-math.radians(3):
            self.detail["phase"] = "await_front"
            return True, 0., "test_rear_turn_await_front", False
        if not allowed:
            self.detail["phase"] = "paused"
            self.resume_since = None
            self.progress_at, self.checkpoint = now, self.progress
            return True, 0., reason or "test_rear_geometry_invalid", False
        if self.detail["phase"] == "paused":
            if self.resume_since is None:
                self.resume_since = now
            if now-self.resume_since < .6:
                return True, 0., "test_rear_turn_settling", False
            self.detail["phase"] = "turning"
            self.progress_at, self.checkpoint = now, self.progress
        if self.progress-self.checkpoint >= .02:
            self.progress_at, self.checkpoint = now, self.progress
        elif now-self.progress_at > 3.:
            return True, 0., "test_rear_turn_stalled", True
        return True, .5*self.direction, "test_rear_turning", False
