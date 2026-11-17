"""Reference turn timing with continuous segment handoff and alignment stop."""
import math

YAW_RATIO = .5
FORWARD_TURN_DEADBAND_DEG = 15.0
MAX_RAD_S = 2.2  # Reference timing coefficient, not a measured chassis speed.
ANGLE_GAIN = 1.6
MIN_ANGLE_RAD = .2618
MAX_ANGLE_RAD = .6
WAIT_AFTER_COMMAND_S = 0.0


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
        """Re-plan at segment boundaries without injecting a zero interval."""
        if abs(bearing_deg) <= FORWARD_TURN_DEADBAND_DEG:
            self.reset()
            return False, 0.0
        d = self.detail
        if d and now < d["until"]:
            return True, d["yaw_fraction"]
        self.detail = {**turn_plan(bearing_deg), "phase": "turning", "started_at": now,
                       "stopped_at": None}
        self.detail["until"] = now+self.detail["duration_s"]
        return True, self.detail["yaw_fraction"]
