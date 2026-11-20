"""Unified proximity guard and dynamic braking envelope for all follow modes.

Uses fresh, bound-identity anchor telemetry directly—including ultra-close
readings whose adjusted distance drops below min_range_m (range_valid=False)—so
proximity is never misinterpreted as target loss or allowed to trigger blind
search rotation.
"""
from .rear_turn import finite

PROXIMITY_STOP_M = 0.5
PROXIMITY_WALK_AWAY_M = 0.6
PROXIMITY_RELEASE_M = 0.8
PROXIMITY_WALK_AWAY_S = 0.3
PROXIMITY_WALK_AWAY_SAMPLES = 3
PROXIMITY_WALK_AWAY_GROWTH_M = 0.05
PROXIMITY_LOSS_GRACE_S = 0.5

BRAKE_SPEED_GAIN_S = 0.35
BRAKE_MAX_M = 0.85
APPROACH_CAP_M = 1.1


def brake_distance_m(vx):
    """Dynamic forward brake distance: 0.50 m at rest, ~0.80 m at 0.85 m/s."""
    speed = max(0.0, float(vx)) if finite(vx) else 0.0
    return min(BRAKE_MAX_M, PROXIMITY_STOP_M + BRAKE_SPEED_GAIN_S * speed)


class ProximityGuard:
    def __init__(self, anchor_ids, tag_id):
        self.anchor_ids = dict(anchor_ids)
        self.tag_id = tag_id
        self.reset()

    def reset(self):
        self.latched = False
        self.last_near_at = None
        self.clear_since = None
        self.clear_last_at = None
        self.clear_samples = 0
        self.clear_start_d = None
        self.clear_prev_d = None
        self.detail = self._snapshot(False, None, None, {})

    def _snapshot(self, near_now, trigger, min_d, anchors_info):
        return {
            "active": self.latched,
            "near_now": near_now,
            "trigger_anchor": trigger,
            "min_adjusted_distance_m": min_d,
            "anchors": anchors_info,
            "stop_distance_m": PROXIMITY_STOP_M,
            "walk_away_release_m": PROXIMITY_WALK_AWAY_M,
            "release_distance_m": PROXIMITY_RELEASE_M,
        }

    def _clear_walk_away(self):
        self.clear_since = None
        self.clear_last_at = None
        self.clear_samples = 0
        self.clear_start_d = None
        self.clear_prev_d = None

    def update(self, now, anchors):
        anchors_info = {}
        valid_dists = {}
        sample_times = []
        for name, expected in self.anchor_ids.items():
            a = (anchors or {}).get(name) or {}
            adjusted = a.get("reference_adjusted") or {}
            age, raw_age = a.get("data_age_ms"), a.get("raw_age_ms")
            raw_d = a.get("distance_m")
            adj_d = adjusted.get("distance_m")
            identity_ok = (
                expected is not None and self.tag_id is not None
                and a.get("configured_anchor_id") == a.get("anchor_id") == expected
                and a.get("tag_id") == self.tag_id
                and a.get("reader_alive") is True
                and not a.get("reader_error") and not a.get("reject_reason")
                and a.get("reacquire_remaining") == 0
                and all(finite(v) and 0 <= v <= 300 for v in (age, raw_age))
            )
            # Ultra-close measurements have positive raw_d but adjusted_d < 0.2m
            # (range_valid=False). Keep them as valid proximity evidence.
            dist_ok = identity_ok and finite(raw_d) and raw_d > 0 and finite(adj_d)
            if dist_ok:
                valid_dists[name] = float(adj_d)
                sample_times.append(now - age / 1000.0)
                anchors_info[name] = {
                    "raw_distance_m": float(raw_d),
                    "adjusted_distance_m": float(adj_d),
                    "range_valid": adjusted.get("range_valid") is True,
                }
        trigger = min(valid_dists, key=valid_dists.get) if valid_dists else None
        min_d = valid_dists[trigger] if trigger is not None else None
        near_now = min_d is not None and min_d <= PROXIMITY_STOP_M
        sample_at = max(sample_times) if sample_times else None

        if near_now:
            self.latched = True
            self.last_near_at = now
            self._clear_walk_away()
        elif self.latched:
            if min_d is not None:
                if min_d >= PROXIMITY_RELEASE_M:
                    self.latched = False
                    self._clear_walk_away()
                elif min_d >= PROXIMITY_WALK_AWAY_M and sample_at is not None:
                    # Release early at >=0.6m only on steady outward walking,
                    # never on brief sway/noise around 0.5m.
                    if (self.clear_since is None
                            or sample_at < self.clear_last_at - .001
                            or sample_at - self.clear_last_at > .3
                            or min_d < self.clear_prev_d - .05):
                        self.clear_since = sample_at
                        self.clear_last_at = sample_at
                        self.clear_samples = 1
                        self.clear_start_d = min_d
                        self.clear_prev_d = min_d
                    elif sample_at > self.clear_last_at + .001:
                        self.clear_last_at = sample_at
                        self.clear_samples += 1
                        self.clear_prev_d = max(self.clear_prev_d, min_d)
                    if (self.clear_samples >= PROXIMITY_WALK_AWAY_SAMPLES
                            and self.clear_last_at - self.clear_since + 1e-9 >= PROXIMITY_WALK_AWAY_S
                            and min_d >= self.clear_start_d + PROXIMITY_WALK_AWAY_GROWTH_M):
                        self.latched = False
                        self._clear_walk_away()
                else:
                    self._clear_walk_away()
            else:
                self._clear_walk_away()
                if (self.last_near_at is None
                        or not 0 <= now - self.last_near_at <= PROXIMITY_LOSS_GRACE_S):
                    self.latched = False

        self.detail = self._snapshot(near_now, trigger, min_d, anchors_info)
        return self.detail
