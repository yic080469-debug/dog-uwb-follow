"""Conservative dual-range gate; range ordering is not calibrated body geometry."""
import math
from collections import deque
import copy

FRONT_REAR_MARGIN_M = .2
FRONT_REAR_SETTLE_S = .6
FRONT_REAR_SYNC_MS = 120
FRONT_RECOVERY_S = .2
FRONT_MEMORY_S = .8


def jumped_anchors(previous, current):
    if previous is None:
        return []
    return [name for name, i in (("A", 0), ("B", 2))
            if current[i] > previous[i] and abs(current[i+1]-previous[i+1]) >
            .35+1.5*(current[i]-previous[i])]


class FrontRearGuard:
    def __init__(self, front, rear, tag_id):
        self.front, self.rear, self.tag_id = front, rear, tag_id
        self.previous = None
        self.range_previous = None
        self.since = None
        self.samples = 0
        self.detail = {}
        self.trusted_front = None
        self.buffers = {"A": deque(maxlen=20), "B": deque(maxlen=20)}
        self.paired_inputs = None

    def pair(self, front, rear, now):
        current = {}
        for key, data, cfg in (("A", rear, self.rear), ("B", front, self.front)):
            value = self.measurement(data, cfg)
            if value is None:
                continue
            at = now-value[1]/1000
            current[key] = (at, data)
            buf = self.buffers[key]
            sequence = data.get("sequence_id")
            if not buf or (sequence is not None and sequence != buf[-1][2]) or (sequence is None and at-buf[-1][0] > .001):
                buf.append((at, copy.deepcopy(data), sequence))
            while buf and now-buf[0][0] > .3:
                buf.popleft()
        self.paired_inputs = None
        if len(current) != 2 or abs(current["A"][0]-current["B"][0]) <= .12:
            return front, rear
        # Pair one delayed stream with a genuinely received older observation;
        # never fabricate timestamps or use pairing to mask a near target.
        az = ((front or {}).get("reference_adjusted") or {}).get("azimuth_deg")
        if (type(az) not in (int, float) or not math.isfinite(az) or abs(az) > 45
                or any(self.measurement(d, cfg)[0] <= .5 for d, cfg in ((front, self.front), (rear, self.rear)))):
            return front, rear
        lagging = "A" if current["A"][0] < current["B"][0] else "B"
        leading = "B" if lagging == "A" else "A"
        stamp, slow = current[lagging]
        candidates = [x for x in self.buffers[leading] if 0 <= now-x[0] <= .3 and abs(x[0]-stamp) <= .12]
        if not candidates:
            return front, rear
        at, fast, _ = min(candidates, key=lambda x: abs(x[0]-stamp))
        aligned = {lagging: copy.deepcopy(slow), leading: copy.deepcopy(fast)}
        for key, sample_at in ((lagging, stamp), (leading, at)):
            aligned[key]["data_age_ms"] = aligned[key]["raw_age_ms"] = max(0., (now-sample_at)*1000)
        self.paired_inputs = (aligned["B"], aligned["A"])
        return self.paired_inputs

    def measurement(self, data, config):
        a = data or {}
        adjusted = a.get("reference_adjusted") or {}
        age, raw_age = a.get("data_age_ms"), a.get("raw_age_ms")
        distance = adjusted.get("distance_m")
        valid = (config.anchor_id is not None and self.tag_id is not None
                 and a.get("configured_anchor_id") == a.get("anchor_id") == config.anchor_id
                 and a.get("tag_id") == self.tag_id and a.get("reader_alive") is True
                 and not a.get("reader_error") and not a.get("reject_reason")
                 and a.get("reacquire_remaining") == 0
                 and adjusted.get("range_valid") is True
                 and all(type(v) in (int, float) and math.isfinite(v)
                         and 0 <= v <= 300 for v in (age, raw_age))
                 and type(distance) in (int, float) and math.isfinite(distance)
                 and config.accepts_range(distance))
        return (distance, age) if valid else None

    def update(self, front, rear, now):
        front, rear = self.pair(front, rear, now)
        reason = self._update(front, rear, now)
        self.detail["buffer_paired"] = self.paired_inputs is not None
        b, a = self.measurement(front, self.front), self.measurement(rear, self.rear)
        if not a or not b or abs(a[1]-b[1]) > FRONT_REAR_SYNC_MS:
            self.range_previous = None
            return reason
        current = (now-a[1]/1000, a[0], now-b[1]/1000, b[0])
        if a[0]-b[0] <= FRONT_REAR_MARGIN_M:
            self.trusted_front = None
        previous = self.range_previous
        self.range_previous = current
        # Also check jumps while rear/ambiguous; front-only history resets there.
        jumped = jumped_anchors(previous, current)
        if jumped:
            self.previous = self.since = None
            self.samples = 0
            self.detail["phase"] = "range_jump"
            self.detail["jumped_anchors"] = jumped
            return "test_front_rear_range_jump"
        if reason is None:
            self.trusted_front = current
        elif reason in ("test_target_behind", "test_front_rear_ambiguous"):
            self.trusted_front = None
        return reason

    def _update(self, front, rear, now):
        b, a = self.measurement(front, self.front), self.measurement(rear, self.rear)
        self.detail = {"phase": "unavailable", "margin_m": FRONT_REAR_MARGIN_M,
                       "distance_basis": "reference_adjusted", "calibrated": False,
                       "A_distance_m": a[0] if a else None,
                       "B_distance_m": b[0] if b else None,
                       "delta_A_minus_B_m": a[0]-b[0] if a and b else None}
        reason = None
        if not a or not b:
            reason = "test_front_rear_unavailable"
        elif abs(a[1]-b[1]) > FRONT_REAR_SYNC_MS:
            self.detail["phase"] = "desync"
            reason = "test_front_rear_desync"
        else:
            current = (now-a[1]/1000, a[0], now-b[1]/1000, b[0])
            prev = self.previous
            jumped = jumped_anchors(prev, current)
            if jumped:
                self.detail["phase"] = "range_jump"
                self.detail["jumped_anchors"] = jumped
                reason = "test_front_rear_range_jump"
            delta = a[0]-b[0]
            if not reason and delta <= FRONT_REAR_MARGIN_M:
                self.detail["phase"] = "rear" if delta < -FRONT_REAR_MARGIN_M else "ambiguous"
                reason = "test_target_behind" if delta < -FRONT_REAR_MARGIN_M else "test_front_rear_ambiguous"
            if not reason:
                sample_at = min(current[0], current[2])
                if self.since is None:
                    self.since, self.samples = sample_at, 1
                elif prev and current[0] > prev[0] and current[2] > prev[2]:
                    self.samples += 1
                self.previous = current
                stable = sample_at-self.since
                trusted = self.trusted_front
                recent_front = trusted is not None and all(
                    0 <= current[i]-trusted[i] <= FRONT_MEMORY_S and
                    abs(current[i+1]-trusted[i+1]) <= .35+1.5*(current[i]-trusted[i])
                    for i in (0, 2))
                required = FRONT_RECOVERY_S if recent_front else FRONT_REAR_SETTLE_S
                self.detail.update(phase="front", stable_s=max(0., stable), samples=self.samples,
                                   required_stable_s=required, recovery="recent_front" if recent_front else "full")
                if stable+1e-9 < required or self.samples < 3:
                    self.detail["phase"] = "front_candidate"
                    return "test_front_rear_settling"
                return None
        self.previous = None
        self.since, self.samples = None, 0
        return reason
