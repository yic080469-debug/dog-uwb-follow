import math
import unittest
from dataclasses import replace
from m20_follow.adaptive_forward import AdaptiveForward
from m20_follow.straight_test import StraightTest
from m20_follow.transport import M20Session
from test_native import ready, settings
from test_straight_test import anchor


class AdaptiveForwardTest(unittest.TestCase):
    def run_speed(self, speed, vx=0., angle=0., elevation=0.):
        f = AdaptiveForward()
        projection = math.cos(math.radians(angle))*math.cos(math.radians(elevation))
        for i in range(31):
            now = 100+i*.05
            output = f.step(now, now, 1+(speed-vx)*projection*i*.05,
                            angle, elevation, replace(ready(now), vx=vx))
        return f, output

    def test_faster_beacon_requests_more_axis_and_stationary_requests_zero(self):
        values = [self.run_speed(v)[1] for v in (0, .2, 1.5)]
        self.assertEqual(values[0], 0)
        self.assertEqual(values[1], .45)
        self.assertGreater(values[2], values[1])
        self.assertLessEqual(values[2], .9)

    def test_ego_compensation_distinguishes_fixed_target_from_pacing_target(self):
        for angle, el in ((0, 0), (30, 20), (-30, -20)):
            f, out = self.run_speed(0, vx=.4, angle=angle, elevation=el)
            self.assertEqual(out, 0)
            f, out = self.run_speed(.4, vx=.4, angle=angle, elevation=el)
            self.assertAlmostEqual(f.detail["target_speed_mps"], .4, places=6)
            self.assertGreater(out, 0)

    def test_decelerates_and_does_not_reverse_for_approaching_tag(self):
        f, out = self.run_speed(.6)
        for i in range(1, 61):
            now = 101.5+i*.05
            out = f.step(now, now, 1.0, 0, 0, ready(now))
        self.assertEqual(out, 0)
        self.assertEqual(self.run_speed(-.4)[1], 0)

    def test_duplicate_stale_jump_and_bad_samples_cannot_accelerate(self):
        f = AdaptiveForward()
        for now in (100, 100.1, 100.2):
            self.assertEqual(f.step(now, 100, 2, 0, 0, ready(now)), 0)
        self.assertEqual(f.step(101, 100, 2, 0, 0, ready(101)), 0)
        f, out = self.run_speed(.4)
        self.assertGreater(out, 0)
        self.assertEqual(f.step(101.55, 101.55, 4., 0, 0, ready(101.55)), 0)
        self.assertEqual(len(f.samples), 1)
        for invalid in (None, float("nan"), float("inf")):
            self.assertEqual(f.step(102, 102, invalid, 0, 0, ready(102)), 0)

    def test_ninety_percent_ceiling_and_stationary_noise(self):
        f = AdaptiveForward()
        for i in range(500):
            now = 100+i*.05
            out = f.step(now, now, 2+i*.05, 0, 0, ready(now))
            self.assertLessEqual(out, .9)
        self.assertGreater(out, .85)
        f.reset()
        for i in range(100):
            now = 100+i*.05
            out = f.step(now, now, 1.3+.01*math.sin(i), 0, 0, ready(now))
        self.assertEqual(out, 0)

    def test_real_controller_runs_without_web_and_stops_on_tag_loss_and_manual_stop(self):
        t = StraightTest(5435, 5435)
        t.confirm(99)
        t.target(anchor(2), 99)
        t.target(anchor(2), 100)
        self.assertTrue(t.start(100, ready(100), [])[0])
        for i in range(1, 61):
            now = 100+i*.05
            reason, distance = t.target(anchor(2+i*.02), now)
            previous = t.fraction
            t.step(now, ready(now), reason, distance, True)
            if previous == 0 and t.fraction > 0:
                self.assertEqual(t.fraction, .45)
            else:
                self.assertLessEqual(t.fraction-previous, .01001)
        self.assertTrue(t.active)
        self.assertGreater(t.fraction, 0)
        self.assertEqual(t.heartbeat_at, 100)  # No browser activity since explicit start.
        t.step(103.1, ready(103.1), "test_tag_unavailable", None, True)
        self.assertEqual((t.fraction, t.yaw_fraction), (0, 0))
        self.assertTrue(t.active)
        self.assertEqual(t.forward.samples, [])
        t.stop()
        self.assertFalse(t.active)
        self.assertFalse(t.heartbeat(104))

    def test_floor_preserves_zero_for_wait_stop_and_near_distance(self):
        for speed in (.09, .2, .6):
            f, out = self.run_speed(speed)
            self.assertGreaterEqual(out, .45)
            self.assertLessEqual(out, .9)
        t = StraightTest(5435, 5435)
        t.confirm(99)
        t.target(anchor(2), 99)
        t.target(anchor(2), 100)
        t.start(100, ready(100), [])
        for i in range(1, 101):
            now = 100+i*.05
            reason, distance = t.target(anchor(2+i*.005), now)
            t.step(now, ready(now), reason, distance, True)
        self.assertGreaterEqual(t.fraction, .45)
        self.assertLessEqual(t.fraction, .9)
        self.assertEqual(t.step(105.05, ready(105.05), None, .5, True), 0)
        self.assertTrue(t.active)
        self.assertEqual(t.forward.samples, [])

    def test_repeated_sequence_cannot_create_new_speed_samples(self):
        t = StraightTest(5435, 5435)
        t.target(anchor(sequence_id=10), 100)
        at = t.target_sample_at
        for now in (100.01, 100.02, 100.03):
            t.target(anchor(sequence_id=10), now)
            self.assertEqual(t.target_sample_at, at)
        t.target(anchor(sequence_id=11), 100.04)
        self.assertGreater(t.target_sample_at, at)

    def test_sender_accepts_ninety_percent_without_browser_but_local_watchdog_latches(self):
        s = M20Session("unused", 1, settings=settings(straight_test_enabled=True))
        s.confirm_test_control(100)
        self.assertTrue(s.start_test_control(100, None))
        for now in (101, 110, 200):
            s._state = ready(now)
            s.set_test_axis(.9, now, 5, None, 100)
            self.assertEqual(s.permitted_test_axes(now+.01), (.9, 0))
        self.assertEqual(s.permitted_test_axes(200.21), (0, 0))
        self.assertTrue(s.test_fault)
        s._state = ready(201)
        s.set_test_axis(.9, 201, 5, None)
        self.assertEqual(s.permitted_test_axes(201.01), (0, 0))
        with self.assertRaises(ValueError):
            s.set_test_axis(.901, 201, 5, None)


class CatchupTest(unittest.TestCase):
    def feed(self, f, distance, start=100., duration=1., bearing=0., elevation=0.):
        result = 0.
        for i in range(int(duration/.05)+1):
            now = start+i*.05
            result = f.step(now, now, distance, bearing, elevation, ready(now))
        return result

    def test_stationary_distant_beacon_is_caught_and_gap_increases_output(self):
        results = []
        for distance in (1.3, 2., 3.):
            f = AdaptiveForward()
            results.append(self.feed(f, distance))
            self.assertEqual(f.detail["target_speed_mps"], 0.)
        self.assertEqual(results[0], 0.)
        self.assertGreaterEqual(results[1], .45)
        self.assertGreater(results[2], results[1])
        self.assertLessEqual(results[2], .9)

    def test_hysteresis_prevents_restart_inside_band_and_stops_at_goal(self):
        f = AdaptiveForward()
        self.assertGreater(self.feed(f, 2.), 0)
        self.assertGreater(self.feed(f, 1.7, 101.05), 0)
        self.assertGreater(self.feed(f, 1.4, 102.1), 0)
        self.assertEqual(self.feed(f, 1.19, 103.15), 0)
        self.assertFalse(f.catching_up)
        self.assertEqual(self.feed(f, 1.4, 104.2), 0)

    def test_range_spike_and_loss_do_not_trigger_blind_catchup(self):
        f = AdaptiveForward()
        self.assertEqual(self.feed(f, 1.3), 0)
        self.assertEqual(f.step(101.05, 101.05, 3., 0, 0, ready(101.05)), 0)
        self.assertEqual(f.step(101.1, 101.1, 1.3, 0, 0, ready(101.1)), 0)
        self.assertEqual(f.step(101.5, 101.1, 3., 0, 0, ready(101.5)), 0)
        self.assertEqual(f.samples, [])

    def test_side_or_high_elevation_does_not_gain_distance_boost(self):
        for angle, elevation in ((60, 0), (-60, 0), (0, 55), (90, 0)):
            self.assertEqual(self.feed(AdaptiveForward(), 3., bearing=angle, elevation=elevation), 0)

    def test_beacon_approaching_does_not_command_catchup(self):
        f = AdaptiveForward()
        for i in range(40):
            now = 100+i*.05
            output = f.step(now, now, 3.-.5*i*.05, 0, 0, ready(now))
        self.assertEqual(output, 0)
        self.assertEqual(f.detail["catchup_speed_mps"], 0)
