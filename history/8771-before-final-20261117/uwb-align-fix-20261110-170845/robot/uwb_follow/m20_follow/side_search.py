"""Bounded side search using recent reliable direction, never a guessed left/right."""
import math
from .rear_turn import finite

def wrap(value):
    return (value+math.pi) % (2*math.pi)-math.pi


class SideSearch:
    def __init__(self):
        self.reset()

    def reset(self):
        self.detail = None
        self.history = None
        self.windows = {}
        self.reference = None
        self.last_yaw = None
        self.progress = self.travel = 0.
        self.direction = 0.
        self.command_direction = 0.
        self.command_progress = self.checkpoint = 0.
        self.progress_at = None

    def stable(self, key, pair, seconds):
        start, previous, count = self.windows.get(key, (pair, pair, 1))
        if pair < previous:
            start, previous, count = pair, pair, 1
        elif pair > previous:
            previous, count = pair, count+1
        self.windows[key] = (start, previous, count)
        return pair-start >= seconds and count >= 3

    @staticmethod
    def geometry(now, c):
        return (c.get("phase") in ("front", "front_candidate", "ambiguous")
                and finite(c.get("pair_at")) and 0 <= now-c["pair_at"] <= .3
                and all(finite(c.get(k)) and .5 < c[k] <= 4
                        for k in ("A_distance_m", "B_distance_m")))

    def step(self, now, yaw, c, reason):
        """Return handled, yaw fraction, reason, latched fault. X is always zero."""
        good = self.geometry(now, c)
        az, el, pair = c.get("B_azimuth_deg"), c.get("B_elevation_deg"), c.get("pair_at")
        front = (good and c["phase"] == "front" and reason is None
                 and finite(az) and abs(az) <= 60 and finite(el) and abs(el) <= 60)
        if self.detail is None:
            if front and finite(yaw):
                heading = wrap(yaw+math.radians(az))
                # Require consistent direction in the reliable front window.
                if self.reference is None or abs(wrap(heading-self.reference)) > math.radians(15):
                    self.windows.pop("remember", None)
                    self.history = None
                    self.reference = heading
                if self.stable("remember", pair, .2):
                    self.history = (pair, yaw, az)
                return False, 0., None, False
            self.windows.pop("remember", None)
            self.reference = None
            trigger = (good and (c["phase"] == "ambiguous"
                        or (reason == "test_target_outside_corridor"
                            and finite(az) and abs(az) > 90 and finite(el) and abs(el) <= 60)))
            if not trigger or not self.history or not finite(yaw):
                return False, 0., None, False
            stamp, previous_yaw, bearing = self.history
            predicted = math.degrees(wrap(previous_yaw+math.radians(bearing)-yaw))
            if not (0 <= now-stamp <= 2 and abs(bearing) >= 20 and 35 <= abs(predicted) <= 120):
                return False, 0., None, False
            self.direction = math.copysign(1., predicted)
            self.last_yaw, self.progress_at = yaw, now
            self.detail = {"phase": "searching", "direction": "left" if self.direction > 0 else "right",
                           "limit_deg": 90., "progress_deg": 0., "travel_deg": 0.,
                           "source_bearing_deg": bearing, "source_age_s": now-stamp,
                           "predicted_bearing_deg": predicted, "no_progress_s": 0.}
            self.history = None  # One remembered observation authorizes one search.
        if not finite(yaw):
            return True, 0., "test_heading_invalid", True
        delta = wrap(yaw-self.last_yaw)
        self.last_yaw = yaw
        if abs(delta) > math.pi/2:
            return True, 0., "test_heading_jump", True
        self.progress += delta*self.direction
        self.travel += abs(delta)
        self.detail.update(progress_deg=math.degrees(self.progress), travel_deg=math.degrees(self.travel))
        if self.command_direction:
            self.command_progress += delta*self.command_direction
            if self.command_progress < -.15:
                return True, 0., "test_side_wrong_direction", True
            if self.command_progress-self.checkpoint >= .02:
                self.progress_at, self.checkpoint = now, self.command_progress
        self.detail["no_progress_s"] = max(0., now-self.progress_at)
        allowed = good and reason in (None, "test_front_rear_ambiguous", "test_front_rear_settling",
                                     "test_target_outside_corridor", "test_target_settling")
        # Angle-only blindness may be searched; stale/invalid ranges may not.
        if front:
            captured = self.stable("capture", pair, .2)
        else:
            captured = False
            self.windows.pop("capture", None)
        if captured and self.detail["phase"] != "paused" and not self.detail.get("captured"):
            self.detail["captured"] = True
            self.detail["phase"] = "aligning"
        aligning = bool(self.detail.get("captured"))
        aligned = aligning and front and abs(az) <= 5
        if self.travel >= math.pi/2-1e-9 and not aligned:
            return True, 0., "test_side_search_limit", True
        if aligning:
            allowed = front
        if not allowed:
            self.detail["phase"] = "paused"
            self.windows.pop("resume", None)
            self.windows.pop("aligned", None)
            self.command_direction = 0.
            self.progress_at = now
            return True, 0., "test_side_search_paused", False
        if self.detail["phase"] == "paused":
            if not self.stable("resume", pair, .6):
                return True, 0., "test_side_search_paused", False
            self.detail["phase"] = "aligning" if aligning else "searching"
        value = math.copysign(.5, az) if aligning and not aligned else .5*self.direction
        result_reason = "test_side_aligning" if aligning else "test_side_searching"
        if aligned:
            value = 0.
            result_reason = "test_side_alignment_settling"
            if self.stable("aligned", pair, .3):
                self.detail["phase"] = "complete"
                return True, 0., "test_side_search_complete", False
        else:
            self.windows.pop("aligned", None)
        if value and self.command_direction and now-self.progress_at > 3:
            return True, 0., "test_side_search_stalled", True
        direction = math.copysign(1., value) if value else 0.
        if direction != self.command_direction:
            self.progress_at = now
            self.command_progress = self.checkpoint = 0.
        self.command_direction = direction
        return True, value, result_reason, False
