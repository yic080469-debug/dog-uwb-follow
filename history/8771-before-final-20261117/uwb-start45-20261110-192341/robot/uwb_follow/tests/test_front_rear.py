import unittest
from dataclasses import replace
from helpers import make_config
import test_straight_test
from test_straight_test import anchor
from test_native import ready
from m20_follow.front_rear import FrontRearGuard


def rear(distance=3., **changes):
    return anchor(distance, **{"configured_anchor_id": 5436, "anchor_id": 5436, **changes})


class FrontRearTest(unittest.TestCase):
    def guard(self):
        config = make_config()
        front = replace(config.anchors[1], anchor_id=5435)
        back = replace(config.anchors[0], anchor_id=5436)
        return FrontRearGuard(front, back, 5435)

    def test_front_must_be_stable_with_new_data_then_allows(self):
        g = self.guard()
        self.assertEqual(g.update(anchor(), rear(), 100), "test_front_rear_settling")
        self.assertEqual(g.update(anchor(), rear(), 100.3), "test_front_rear_settling")
        self.assertIsNone(g.update(anchor(), rear(), 100.7))
        self.assertEqual(g.detail["phase"], "front")
        self.assertEqual(g.detail["delta_A_minus_B_m"], .5)

    def test_rear_and_ambiguous_never_allow_even_with_front_zero_bearing(self):
        for distance, phase, reason in [(2., "rear", "test_target_behind"),
                (2.5, "ambiguous", "test_front_rear_ambiguous"),
                (2.69, "ambiguous", "test_front_rear_ambiguous")]:
            g = self.guard()
            for i in range(30):
                self.assertEqual(g.update(anchor(), rear(distance), 100+i*.05), reason)
                self.assertEqual(g.detail["phase"], phase)

    def test_bad_missing_wrong_identity_stale_reader_and_reacquisition_fail_closed(self):
        bads = [None, rear(tag_id=1), rear(anchor_id=1), rear(reader_alive=False),
                rear(data_age_ms=301), rear(raw_age_ms=301), rear(data_age_ms=True),
                rear(reader_error="io"), rear(reacquire_remaining=1), rear(reject_reason="sequence"),
                rear(distance=float("nan")), rear(distance=.1), rear(distance=9.),
                rear(reference_adjusted={"range_valid": False})]
        for a in bads:
            with self.subTest(a=a):
                g = self.guard()
                self.assertEqual(g.update(anchor(), a, 100), "test_front_rear_unavailable")
                self.assertEqual(g.update(anchor(), rear(), 101), "test_front_rear_settling")
        self.assertEqual(self.guard().update(None, rear(), 100), "test_front_rear_unavailable")

    def test_desync_and_rear_range_jump_wait_and_reset_settling(self):
        g = self.guard()
        self.assertEqual(g.update(anchor(), rear(data_age_ms=200), 100), "test_front_rear_desync")
        g.update(anchor(), rear(), 101)
        g.update(anchor(), rear(), 101.3)
        self.assertIsNone(g.update(anchor(), rear(), 101.7))
        self.assertEqual(g.update(anchor(), rear(4.), 101.75), "test_front_rear_range_jump")
        self.assertEqual(g.update(anchor(), rear(4.), 101.8), "test_front_rear_settling")

    def test_repeated_pair_does_not_complete_stability(self):
        g = self.guard()
        g.update(anchor(data_age_ms=0), rear(data_age_ms=0), 100)
        for i in range(1, 4):
            self.assertEqual(g.update(anchor(data_age_ms=i*50), rear(data_age_ms=i*50),
                                     100+i*.05), "test_front_rear_settling")
        self.assertEqual(g.samples, 1)

    def test_rear_range_jump_also_resets_front_rear_gate(self):
        g = self.guard()
        self.assertEqual(g.update(anchor(3.5), rear(2.), 100), "test_target_behind")
        self.assertEqual(g.update(anchor(3.5), rear(1.), 100.05), "test_front_rear_range_jump")
        self.assertEqual(g.detail["phase"], "range_jump")

    def test_recent_front_recovers_after_short_spike_with_new_pairs(self):
        g = self.guard()
        for now in (100., 100.3, 100.7):
            g.update(anchor(), rear(), now)
        self.assertEqual(g.update(anchor(), rear(4.), 100.75), "test_front_rear_range_jump")
        self.assertEqual(g.update(anchor(), rear(), 100.8), "test_front_rear_range_jump")
        self.assertEqual(g.update(anchor(), rear(), 100.85), "test_front_rear_settling")
        self.assertEqual(g.update(anchor(), rear(), 100.95), "test_front_rear_settling")
        self.assertIsNone(g.update(anchor(), rear(), 101.05))
        self.assertEqual(g.detail["required_stable_s"], .2)

    def test_long_loss_and_rear_evidence_require_full_stability(self):
        for rear_evidence in (False, True):
            g = self.guard()
            for now in (100., 100.3, 100.7):
                g.update(anchor(), rear(), now)
            if rear_evidence:
                g.update(anchor(), rear(2.4), 100.75)
                g.update(anchor(), rear(), 100.8)
                start = 100.85
            else:
                g.update(anchor(), None, 101.6)
                start = 101.7
            for dt in (0., .1, .2, .3):
                self.assertEqual(g.update(anchor(), rear(), start+dt), "test_front_rear_settling")
            self.assertEqual(g.detail["required_stable_s"], .6)
            self.assertIsNone(g.update(anchor(), rear(), start+.61))

    def test_direction_wait_zeros_axes_cancels_segment_and_keeps_lease(self):
        for reason in ("test_front_rear_unavailable", "test_front_rear_desync",
                       "test_front_rear_range_jump", "test_target_behind",
                       "test_front_rear_ambiguous", "test_front_rear_settling"):
            t = test_straight_test.StraightTestCase().new_test()
            t.bearing_deg = 30
            t.heartbeat(100.1)
            t.step(100.1, ready(100.1), None, 2.5, True)
            self.assertGreater(t.yaw_fraction, 0)
            self.assertGreater(t.fraction, 0)
            t.step(100.2, ready(100.2), reason, 2.5, True)
            self.assertEqual((t.fraction, t.yaw_fraction), (0, 0))
            self.assertIsNone(t.turn.detail)
            self.assertTrue(t.active)
            self.assertEqual(t.target_wait_reason, reason)


if __name__ == "__main__":
    unittest.main()
