"""Bounded front-only continuity using fresh B and recently confirmed dual ranges.

Never manufactures rear measurements or renews dual confidence from one station.
"""
import math
from collections import Counter


def finite(v):
    return type(v) in (int, float) and math.isfinite(v)


class TrackingContinuity:
    def __init__(self):
        self.trusted = None
        self.previous_b = None
        self.counts = Counter()
        self.last_cause = None
        self.detail = {}

    def apply(self, now, active, b_reason, direction_reason, context, bearing, distance, yaw, anchors):
        cause = direction_reason or b_reason
        if cause != self.last_cause:
            self.counts[cause or "valid"] += 1
            self.last_cause = cause
        b = anchors.get("B") or {}
        age = b.get("data_age_ms")
        b_at = now-age/1000 if finite(age) and 0 <= age <= 300 else None
        # A target-settling result still contains a fresh, bounded B sample.
        # It may bridge a short front/rear settling interval after dual
        # confidence was established, but never a range jump or stale sample.
        b_usable = b_reason in (None, "test_target_settling")
        valid_b = (b_usable and finite(b_at) and finite(distance)
                   and .5 < distance and finite(bearing) and abs(bearing) <= 45)
        # A rear-only range spike must not discard a still-valid front track.
        # Never bridge a B spike, changed range ordering, or a proximity stop.
        a_distance, b_distance = context.get("A_distance_m"), context.get("B_distance_m")
        rear_only_jump = (direction_reason == "test_front_rear_range_jump"
                          and context.get("jumped_anchors") == ["A"]
                          and all(finite(v) and v > .5 for v in (a_distance, b_distance))
                          and a_distance-b_distance > .2)
        previous = self.previous_b
        continuous = (valid_b and previous is not None and 0 <= b_at-previous[0] <= .3
                      and abs(distance-previous[1]) <= .15+1.5*(b_at-previous[0]))
        if valid_b:
            self.previous_b = (b_at, distance)
        else:
            self.previous_b = None
        if not active:
            self.trusted = None
        if (active and direction_reason is None and valid_b and finite(yaw)
                and context.get("phase") == "front"):
            paired_at = context.get("pair_at")
            self.trusted = (paired_at if finite(paired_at) else now, yaw)
        if (direction_reason in ("test_target_behind", "test_front_rear_ambiguous")
                or (direction_reason == "test_front_rear_range_jump" and not rear_only_jump)):
            self.trusted = None
        degraded = False
        # Only loss/desynchronization can degrade. Never suppress a contrary rear
        # detection, front range jump, invalid B, or initial acquisition blocker.
        continuity_reason = direction_reason in (
            "test_front_rear_unavailable", "test_front_rear_desync",
            "test_front_rear_settling") or (
                direction_reason is None and b_reason == "test_target_settling") or rear_only_jump
        if (active and continuity_reason
                and continuous and self.trusted is not None and finite(yaw)):
            at, reference = self.trusted
            rotated = abs((yaw-reference+math.pi) % (2*math.pi)-math.pi)
            rear_distance = context.get("A_distance_m")
            rear_clear = not finite(rear_distance) or rear_distance > .5
            if 0 <= now-at <= 1. and rotated <= math.radians(30) and rear_clear:
                context = {**context, "phase": "front_single", "degraded": True,
                           "front_sample_at": b_at, "dual_confidence_age_s": now-at}
                cause, degraded = None, True
        self.detail = {"raw_reason": direction_reason or b_reason, "effective_reason": cause,
                       "buffer_paired": context.get("buffer_paired", False),
                       "front_only": degraded, "front_only_limit_s": 1.,
                       "rear_only_range_jump": rear_only_jump,
                       "front_only_max_axis": .45, "transitions": dict(self.counts),
                       "anchors": {k: {f: a.get(f) for f in
                           ("data_age_ms", "raw_age_ms", "reader_error", "reject_reason", "reacquire_remaining")}
                           for k, a in anchors.items()}}
        ages = [(anchors.get(k) or {}).get("data_age_ms") for k in ("A", "B")]
        self.detail["raw_pair_time_difference_ms"] = abs(ages[0]-ages[1]) if all(finite(a) for a in ages) else None
        return cause, context
