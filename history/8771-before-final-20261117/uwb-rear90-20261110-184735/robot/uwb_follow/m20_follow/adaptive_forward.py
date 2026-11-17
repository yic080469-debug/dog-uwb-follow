"""Approximate radial target speed with ego-motion compensation and axis feedback.

No calibrated m/s-to-axis conversion is assumed. Only fresh accepted UWB
samples are differentiated; this is not a full 3D target velocity solution.
"""
import math
from .rear_turn import finite


MIN_MOVING_FORWARD_FRACTION = .6
MAX_FORWARD_FRACTION = .9


class AdaptiveForward:
    def __init__(self):
        self.reset()

    def reset(self):
        self.samples = []
        self.integral = 0.
        self.speed = None
        self.detail = {"phase": "warming", "target_speed_mps": None}

    def step(self, now, at, distance, bearing, elevation, state):
        values = (now, at, distance, bearing, elevation, state.vx, state.vy)
        if not all(finite(v) for v in values) or not 0 <= now-at <= .3:
            self.reset()
            self.detail["phase"] = "invalid_sample"
            return 0.
        # Project chassis translation onto the measured line of sight.
        az, el = math.radians(bearing), math.radians(elevation)
        projection = math.cos(az)*math.cos(el)
        ego = (state.vx*math.cos(az)+state.vy*math.sin(az))*math.cos(el)
        if self.samples:
            previous = self.samples[-1]
            dt = at-previous[0]
            if dt == 0:
                return self.detail.get("desired_fraction", 0.)
            if dt < 0 or dt > .3 or abs(distance-previous[1]) > .35+1.5*dt:
                self.reset()
            else:
                travelled = previous[2]+.5*(ego+previous[3])*dt
        if not self.samples:
            dt, travelled = 0., 0.
        self.samples.append((at, distance, travelled, ego))
        self.samples = [s for s in self.samples if at-s[0] <= .7]
        if len(self.samples) < 5 or at-self.samples[0][0] < .35:
            self.detail = {"phase": "warming", "target_speed_mps": None,
                           "samples": len(self.samples), "desired_fraction": 0.}
            return 0.
        ts = [s[0]-self.samples[0][0] for s in self.samples]
        ys = [s[1]+s[2] for s in self.samples]
        tm, ym = sum(ts)/len(ts), sum(ys)/len(ys)
        radial = sum((t-tm)*(y-ym) for t,y in zip(ts,ys))/sum((t-tm)**2 for t in ts)
        # At near-sideways bearings there is no reliable forward speed projection.
        if projection < .35 or abs(radial) > 3.:
            self.reset()
            self.detail["phase"] = "unreliable_projection"
            return 0.
        raw = max(0., min(1.5, radial/projection))
        alpha = dt/(.25+dt)
        self.speed = raw if self.speed is None else self.speed+alpha*(raw-self.speed)
        target = self.speed if self.speed > .08 else 0.
        if target == 0.:
            self.integral = 0.
            desired = 0.
        else:
            error = target-state.vx
            proposed = self.integral+.15*error*dt
            value = .25*target+.12*error+proposed
            # Integrate toward the available moving band, without winding up at either bound.
            if (MIN_MOVING_FORWARD_FRACTION < value < MAX_FORWARD_FRACTION) or (value >= MAX_FORWARD_FRACTION and error < 0) or (value <= MIN_MOVING_FORWARD_FRACTION and error > 0):
                self.integral = max(-MAX_FORWARD_FRACTION, min(MAX_FORWARD_FRACTION, proposed))
            desired = max(MIN_MOVING_FORWARD_FRACTION, min(MAX_FORWARD_FRACTION, .25*target+.12*error+self.integral))
        self.detail = {"phase": "tracking" if target else "stationary",
                       "radial_speed_mps": radial, "target_speed_mps": target,
                       "robot_speed_mps": state.vx, "desired_fraction": desired,
                       "samples": len(self.samples), "approximate": True}
        return desired
