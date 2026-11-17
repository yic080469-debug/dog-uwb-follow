"""Side search ending on fresh beacon alignment, never on a fixed rotation angle."""
import math
from statistics import median
from .rear_turn import finite

def wrap(value):
    return (value+math.pi) % (2*math.pi)-math.pi


class SideSearch:
    def __init__(self):
        self.reset()

    def reset(self):
        self.detail = None
        self.eligibility = {"reason": "side_no_direction"}
        self.history = None
        self.windows = {}
        self.reference = None
        self.last_yaw = None
        self.progress = self.travel = 0.
        self.direction = 0.
        self.command_direction = 0.
        self.command_progress = self.checkpoint = 0.
        self.progress_at = None
        self.blind_at = self.blind_yaw = None
        self.blind_exhausted = False
        self.search_started = None
        self.bearing_history = []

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
                 and finite(az) and abs(az) <= 90 and finite(el) and abs(el) <= 60)
        if self.detail is None:
            # Remember side direction before reaching the ambiguous range seam.
            # front_candidate supplies current positive range ordering, without
            # granting permission to drive forward before its normal settling.
            direction_valid = (good and c["phase"] in ("front", "front_candidate")
                               and reason in (None, "test_front_rear_settling", "test_target_settling")
                               and finite(az) and abs(az) <= 60 and finite(el) and abs(el) <= 60
                               and finite(yaw))
            if direction_valid:
                heading = wrap(yaw+math.radians(az))
                if self.reference is None or abs(wrap(heading-self.reference)) > math.radians(15):
                    self.windows.pop("remember", None)
                    if self.history and (az*self.history[2] <= 0 or abs(az) < 20):
                        self.history = None
                    self.reference = heading
                if self.stable("remember", pair, .2):
                    self.history = (pair, yaw, az)
            else:
                self.windows.pop("remember", None)
                self.reference = None
            self.eligibility = {"reason": "side_not_needed"}
            blind_reason = reason in ("test_tag_unavailable", "test_front_rear_unavailable", "test_front_rear_desync")
            near = any(finite(c.get(k)) and c[k] <= .5 for k in ("A_distance_m", "B_distance_m"))
            blind_start = (not good and blind_reason and not near and self.history
                           and 0 <= now-self.history[0] <= .5 and abs(self.history[2]) >= 20)
            if not good and not blind_start:
                self.eligibility["reason"] = ("side_proximity_stop" if any(
                    finite(c.get(k)) and c[k] <= .5 for k in ("A_distance_m", "B_distance_m"))
                    else "side_ranges_unavailable")
                return False, 0., None, False
            trigger = (blind_start or c["phase"] == "ambiguous" or
                       (finite(az) and abs(az) >= 50 and finite(el) and abs(el) <= 60
                        and reason in (None, "test_front_rear_settling", "test_target_settling",
                                       "test_target_outside_corridor")))
            if not trigger:
                return False, 0., None, False
            if not self.history or not finite(yaw):
                self.eligibility["reason"] = "side_no_direction" if finite(yaw) else "test_heading_invalid"
                return False, 0., None, False
            stamp, previous_yaw, bearing = self.history
            age = now-stamp
            predicted = math.degrees(wrap(previous_yaw+math.radians(bearing)-yaw))
            self.eligibility.update(history_age_s=age, source_bearing_deg=bearing,
                                    predicted_bearing_deg=predicted)
            # Older history needs current angle agreement in side, so it cannot
            # steer toward a target which crossed to the opposite side.
            corroborated = (finite(az) and finite(el) and abs(el) <= 60
                            and 20 <= abs(az) <= 90 and az*predicted > 0)
            if not (0 <= age <= 2 or (2 < age <= 5 and corroborated)):
                self.eligibility["reason"] = "side_direction_expired"
                return False, 0., None, False
            if not (abs(bearing) >= 20 and 20 <= abs(predicted) <= 120):
                self.eligibility["reason"] = "side_direction_not_lateral"
                return False, 0., None, False
            if good and finite(az) and abs(az) >= 20 and az*predicted < 0:
                self.eligibility["reason"] = "side_direction_conflict"
                return False, 0., None, False
            self.eligibility["reason"] = "side_ready"
            self.direction = math.copysign(1., predicted)
            self.last_yaw, self.progress_at = yaw, now
            self.search_started = now
            self.blind_at = self.blind_yaw = None
            self.blind_exhausted = False
            self.bearing_history = []
            self.detail = {"phase": "searching", "direction": "left" if self.direction > 0 else "right",
                           "limit_deg": 120., "completion_basis": "stable_front_bearing", "progress_deg": 0., "travel_deg": 0.,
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
            # A fresh front capture can make the measured bearing cross zero
            # while the chassis is still settling. Do not latch a wrong-way
            # fault during that alignment phase; the filtered command below
            # handles the reversal. Keep the guard for the blind search phase.
            if self.command_progress < -.30 and not self.detail.get("captured"):
                return True, 0., "test_side_wrong_direction", True
            if self.command_progress-self.checkpoint >= .02:
                self.progress_at, self.checkpoint = now, self.command_progress
        self.detail["no_progress_s"] = max(0., now-self.progress_at)
        if self.travel > math.radians(120) or now-self.search_started > 8.:
            self.detail["phase"] = "paused"
            if front and abs(az) <= 8 and self.stable("limit_aligned", pair, .2):
                self.detail["phase"] = "complete"
                return True, 0., "test_side_search_complete", False
            return True, 0., "test_side_search_limit", False
        allowed = good and reason in (None, "test_front_rear_ambiguous", "test_front_rear_settling",
                                     "test_target_outside_corridor", "test_target_settling")
        # Angle-only blindness may be searched; stale/invalid ranges may not.
        if front and abs(az) <= 60:
            captured = self.stable("capture", pair, .2)
        else:
            captured = False
            self.windows.pop("capture", None)
        if captured and self.detail["phase"] != "paused" and not self.detail.get("captured"):
            self.detail["captured"] = True
            self.detail["phase"] = "aligning"
        aligning = bool(self.detail.get("captured"))
        if front:
            self.bearing_history = [(at, value) for at, value in self.bearing_history
                                    if now-at <= .35]
            self.bearing_history.append((now, az))
            filtered_az = median(value for _, value in self.bearing_history[-5:])
        else:
            self.bearing_history.clear()
            filtered_az = None
        # Before capture, use the current raw bearing so entering the center
        # deadband can stop immediately. Once captured, use the short median
        # history to suppress jitter around zero.
        control_az = filtered_az if aligning else az
        self.detail["front_bearing_deg"] = control_az
        # Give the alignment phase a little hysteresis so one noisy sample
        # cannot reverse a full-speed turn at the center line.
        aligned = aligning and front and abs(control_az) <= 10
        if aligning:
            allowed = front
        if not allowed:
            # An accepted recent direction can bridge one short UWB gap. Only
            # angular output is used; range jumps/proximity never grant a bridge.
            blind_reason = reason in ("test_tag_unavailable", "test_front_rear_unavailable", "test_front_rear_desync")
            near = any(finite(c.get(k)) and c[k] <= .5 for k in ("A_distance_m", "B_distance_m"))
            if blind_reason and not near and not self.blind_exhausted:
                if self.blind_at is None:
                    self.blind_at, self.blind_yaw = now, yaw
                elapsed = now-self.blind_at
                rotated = abs(wrap(yaw-self.blind_yaw))
                self.detail.update(blind_seconds=elapsed, blind_degrees=math.degrees(rotated))
                if elapsed < .75 and rotated < math.radians(35):
                    self.detail["phase"] = "blind_search"
                    value = .5*self.direction
                    self.command_direction = self.direction
                    return True, value, "test_side_blind_search", False
                self.blind_exhausted = True
            self.detail["phase"] = "paused"
            self.windows.pop("resume", None)
            self.windows.pop("aligned", None)
            self.command_direction = 0.
            self.progress_at = now
            return True, 0., "test_side_search_paused", False
        if self.detail["phase"] == "paused":
            if not self.stable("resume", pair, .2):
                return True, 0., "test_side_search_paused", False
            self.detail["phase"] = "aligning" if aligning else "searching"
        if self.detail["phase"] == "blind_search":
            self.detail["phase"] = "aligning" if aligning else "searching"
        if aligning and not aligned:
            # Only the final alignment segment is slowed. Large side angles
            # continue using the full search speed.
            magnitude = min(.5, max(.18, .5*abs(control_az)/45.))
            value = math.copysign(magnitude, control_az)
        else:
            value = .5*self.direction
        result_reason = "test_side_aligning" if aligning else "test_side_searching"
        # Stop rotation as soon as a valid front sample enters the deadband,
        # including while capture is settling; only stable fresh pairs finish.
        if front and abs(control_az) <= 10:
            value = 0.
            result_reason = "test_side_alignment_settling"
            if aligned and self.stable("aligned", pair, .3):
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
