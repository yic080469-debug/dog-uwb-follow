"""Small forward assist for a confirmed, visible front target during a turn."""
import math

TURN_FORWARD_FRACTION = .10  # Normalized command, not a calibrated speed.
TURN_FORWARD_MIN_DISTANCE_M = 1.5


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def turn_forward_fraction(now, yaw, target_reason, context, sample_at):
    c = context or {}
    if (target_reason is not None or c.get("phase") != "front"
            or c.get("degraded") or not finite(yaw) or not yaw):
        return 0.
    if not all(finite(at) and 0 <= now-at <= .3
               for at in (sample_at, c.get("pair_at"))):
        return 0.
    if not all(finite(c.get(k)) and TURN_FORWARD_MIN_DISTANCE_M < c[k] <= 4.
               for k in ("A_distance_m", "B_distance_m")):
        return 0.
    az, el = c.get("B_azimuth_deg"), c.get("B_elevation_deg")
    # Never creep on a stale segment that still points away from the target.
    if (not finite(az) or not 10. < abs(az) <= 90.
            or not finite(el) or abs(el) > 45. or yaw*az <= 0):
        return 0.
    return TURN_FORWARD_FRACTION
