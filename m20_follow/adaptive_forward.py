"""Approximate radial target speed with ego-motion compensation and axis feedback.

No calibrated m/s-to-axis conversion is assumed. Only fresh accepted UWB
samples are differentiated; this is not a full 3D target velocity solution.
"""
import math
from statistics import median
from .rear_turn import finite


MIN_MOVING_FORWARD_FRACTION = .45
MAX_FORWARD_FRACTION = .9
FOLLOW_DISTANCE_M = 1.2
CATCHUP_ENTER_M = 1.5
CATCHUP_GAIN_PER_S = .6
MAX_CATCHUP_SPEED_MPS = .6
CATCHUP_AXIS_PER_M = .2
RANGE_CATCHUP_MIN_M = 1.8


class AdaptiveForward:
    def __init__(self):
        self.reset()

    def reset(self):
        self.samples = []
        self.integral = 0.
        self.speed = None
        self.catching_up = False
        self.detail = {"phase": "warming", "target_speed_mps": None}

    def range_catchup(self, distance, bearing, elevation, projection, phase):
        """Use confirmed distance while the speed estimate warms up.

        The caller already checks freshness and per-sample range jumps; the
        controller separately requires a confirmed front direction. Three new
        samples over 0.1s are needed, never extrapolated target coordinates.
        """
        filtered = median(s[1] for s in self.samples[-5:])
        clear = (len(self.samples) >= 3 and self.samples[-1][0]-self.samples[0][0] >= .1-1e-9
                 and min(distance, filtered) >= RANGE_CATCHUP_MIN_M
                 and abs(bearing) <= 45 and abs(elevation) <= 45 and projection >= .35)
        gap = max(0., filtered-FOLLOW_DISTANCE_M)
        desired = (min(MAX_FORWARD_FRACTION,
                       MIN_MOVING_FORWARD_FRACTION+min(.3, CATCHUP_AXIS_PER_M*gap)*projection)
                   if clear else 0.)
        self.detail = {"phase": "range_catching_up" if clear else phase,
                       "speed_estimate_ready": False, "target_speed_mps": None,
                       "filtered_distance_m": filtered, "distance_error_m": gap,
                       "follow_distance_m": FOLLOW_DISTANCE_M, "catchup_enter_m": RANGE_CATCHUP_MIN_M,
                       "samples": len(self.samples), "desired_fraction": desired,
                       "approximate": True}
        return desired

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
            return self.range_catchup(distance, bearing, elevation, projection, "warming")
        ts = [s[0]-self.samples[0][0] for s in self.samples]
        ys = [s[1]+s[2] for s in self.samples]
        tm, ym = sum(ts)/len(ts), sum(ys)/len(ys)
        radial = sum((t-tm)*(y-ym) for t,y in zip(ts,ys))/sum((t-tm)**2 for t in ts)
        # At near-sideways bearings there is no reliable forward speed projection.
        if projection < .35:
            self.reset()
            self.detail["phase"] = "unreliable_projection"
            return 0.
        if abs(radial) > 3.:
            self.speed = None
            return self.range_catchup(distance, bearing, elevation, projection, "unreliable_speed")
        raw = max(0., min(1.5, radial/projection))
        alpha = dt/(.25+dt)
        self.speed = raw if self.speed is None else self.speed+alpha*(raw-self.speed)
        beacon_speed = self.speed if self.speed > .08 else 0.
        # Range feedback closes a gap even after the beacon has stopped.
        # Median rejects small range spikes; hysteresis avoids chatter near the goal.
        filtered_distance = median(s[1] for s in self.samples[-5:])
        gap = max(0., filtered_distance-FOLLOW_DISTANCE_M)
        if min(distance, filtered_distance) <= FOLLOW_DISTANCE_M:
            self.catching_up = False
        elif filtered_distance >= CATCHUP_ENTER_M:
            self.catching_up = True
        # Catch-up is a forward action, not an alternative to side/rear alignment.
        catchup = (min(MAX_CATCHUP_SPEED_MPS, CATCHUP_GAIN_PER_S*gap)*projection
                   if self.catching_up and abs(bearing) <= 45 and abs(elevation) <= 45 else 0.)
        approaching = -radial/projection
        if approaching > .3:
            # A beacon clearly coming back toward us does not need forward
            # speed tracking. At near/mid range cancel catch-up immediately;
            # at far range (>2.2m), attenuate catch-up smoothly so UWB range
            # jitter or multipath settling does not trigger false stops, while
            # a truly rapid return still zeroes catch-up.
            beacon_speed = 0.
            self.speed = 0.
            if filtered_distance < 2.2:
                catchup = 0.
            else:
                catchup = max(0., catchup - .5*approaching)
        target = min(1.5, beacon_speed+catchup)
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
            base = max(MIN_MOVING_FORWARD_FRACTION, .25*target+.12*error+self.integral)
            # Explicit axis feedforward prevents the 45% moving floor from
            # swallowing all distance compensation. Sender slew and 90% cap remain.
            boost = min(.3, CATCHUP_AXIS_PER_M*gap)*projection if catchup else 0.
            desired = min(MAX_FORWARD_FRACTION, base+boost)
        self.detail = {"phase": "catching_up" if catchup else "tracking" if target else "stationary",
                       "radial_speed_mps": radial, "target_speed_mps": beacon_speed,
                       "desired_speed_mps": target, "catchup_speed_mps": catchup,
                       "distance_error_m": gap, "filtered_distance_m": filtered_distance,
                       "follow_distance_m": FOLLOW_DISTANCE_M, "catchup_enter_m": CATCHUP_ENTER_M,
                       "robot_speed_mps": state.vx, "desired_fraction": desired,
                       "samples": len(self.samples), "approximate": True}
        self.detail["speed_estimate_ready"] = True
        return desired
