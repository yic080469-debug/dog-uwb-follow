"""Three fresh range samples reject isolated spikes before follow guards.

Raw data remains available for diagnosis. Proximity bypasses filtering, and
stale/invalid frames never inherit a previous accepted distance.
"""
from statistics import median

from .rear_turn import finite


class FollowRangeFilter:
    def __init__(self, anchor_ids, tag_id):
        self.anchor_ids, self.tag_id = anchor_ids, tag_id
        self.history = {}

    def apply(self, now, anchors):
        return {name: self.sample(name, anchors.get(name), now) for name in self.anchor_ids}

    def sample(self, name, data, now):
        a = data or {}
        adjusted = a.get('reference_adjusted') or {}
        age, raw_age, d = a.get('data_age_ms'), a.get('raw_age_ms'), adjusted.get('distance_m')
        good = (self.anchor_ids[name] is not None and self.tag_id is not None
                and a.get('configured_anchor_id') == a.get('anchor_id') == self.anchor_ids[name]
                and a.get('tag_id') == self.tag_id and a.get('reader_alive') is True
                and not a.get('reader_error') and not a.get('reject_reason')
                and a.get('reacquire_remaining') == 0 and adjusted.get('range_valid') is True
                and all(finite(v) and 0 <= v <= 300 for v in (age, raw_age))
                and finite(d) and d > 0)
        if not good or d <= .5:
            self.history.pop(name, None)
            return data
        at, sequence = now-age/1000, a.get('sequence_id')
        el = adjusted.get('elevation_deg')
        el_val = el if finite(el) else None
        samples = self.history.get(name, [])
        if samples and (at < samples[-1][0]-.001 or at-samples[-1][0] > .15):
            samples = []
        if not samples or (sequence is not None and sequence != samples[-1][2]) or (
                sequence is None and at > samples[-1][0]+.001):
            samples.append((at, d, sequence, el_val))
        samples = [s for s in samples if -.001 <= at-s[0] <= .151][-3:]
        self.history[name] = samples
        distance = median(s[1] for s in samples) if len(samples) == 3 else d
        filtered_el = (median(s[3] for s in samples)
                       if len(samples) == 3 and all(s[3] is not None for s in samples) else el)
        new_adjusted = {**adjusted, 'distance_m': distance}
        if filtered_el is not None:
            new_adjusted['elevation_deg'] = filtered_el
        return {**a, 'reference_adjusted': new_adjusted,
                'range_filter': {'raw_distance_m': d, 'filtered_distance_m': distance,
                                 'raw_elevation_deg': el, 'filtered_elevation_deg': filtered_el,
                                 'samples': len(samples), 'method': 'median3',
                                 'latest_sample_at': at}}
