"""Nonblocking equivalent of m20s_approach's configured timed turn action."""
import math

YAW_RATIO = .5
MAX_RAD_S = 2.2  # Reference timing coefficient, not a measured chassis speed.
ANGLE_GAIN = 1.6
MIN_ANGLE_RAD = .2618
MAX_ANGLE_RAD = .6
WAIT_AFTER_COMMAND_S = .5
STATIONARY_S = .6


def turn_plan(bearing_deg):
    angle = max(MIN_ANGLE_RAD, min(MAX_ANGLE_RAD, abs(math.radians(bearing_deg))))
    yaw = YAW_RATIO if bearing_deg > 0 else -YAW_RATIO
    return {"requested_bearing_deg": bearing_deg,
            "planned_angle_deg": math.copysign(math.degrees(angle), bearing_deg),
            "duration_s": angle*ANGLE_GAIN/(MAX_RAD_S*YAW_RATIO), "yaw_fraction": yaw}


class ApproachTurn:
    def __init__(self):
        self.reset()

    def reset(self):
        self.detail = None

    def step(self, now, bearing_deg, state):
        """Return busy/yaw. Each completed action emits zero before re-observing."""
        d = self.detail
        if d and d["phase"] == "turning":
            if now < d["until"]:
                return True, d["yaw_fraction"]
            d.update(phase="settling", stopped_at=now)
            return True, 0.0
        if d and d["phase"] == "settling":
            since = state.stationary_since
            if (now-d["stopped_at"] < WAIT_AFTER_COMMAND_S or since is None
                    or now-max(since, d["stopped_at"]) < STATIONARY_S
                    or any(abs(v) > .03 for v in (state.vx, state.vy, state.wz))):
                return True, 0.0
            self.detail = None
        if abs(bearing_deg) <= 5:
            return False, 0.0
        self.detail = {**turn_plan(bearing_deg), "phase": "turning", "started_at": now,
                       "stopped_at": None}
        self.detail["until"] = now+self.detail["duration_s"]
        return True, self.detail["yaw_fraction"]
