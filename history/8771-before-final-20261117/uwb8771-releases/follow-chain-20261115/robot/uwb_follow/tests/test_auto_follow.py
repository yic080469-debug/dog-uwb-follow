import json
import tempfile
import unittest
from pathlib import Path

from m20_follow.auto_follow import AutoFollow


class AutomaticTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.path = Path(self.tmp.name)/"stop.json"
        self.config = {"enabled": True, "exclusive_control": True}
        self.auto = AutoFollow(self.config, self.path)

    def step(self, at, **changes):
        args = dict(target_ok=True, pair_at=at-.01, active=False, robot_ready=True,
                    prepare_blocker=None, mode=2, assist_status="native_avoidance_ready")
        args.update(changes)
        return self.auto.step(at, **args)

    def acquire(self, **changes):
        actions = []
        for i in range(12):
            actions.append(self.step(100+i*.1, **changes))
        return actions

    def test_no_tag_or_only_heartbeats_never_starts(self):
        for i in range(100):
            self.assertIsNone(self.step(100+i*.1, target_ok=False, pair_at=None))

    def test_fresh_advancing_pairs_start_without_browser(self):
        self.assertNotIn("start", self.acquire()[:10])
        self.assertEqual(self.auto.phase, "starting")

    def test_frozen_frame_cannot_satisfy_acquisition(self):
        for i in range(100):
            self.assertIsNone(self.step(100+i*.05, pair_at=100))

    def test_wrong_identity_or_gap_resets_confirmation(self):
        for i in range(8): self.step(100+i*.1)
        self.step(100.8, target_ok=False)
        self.assertIsNone(self.step(100.9))
        self.assertIsNone(self.step(102.))

    def test_manual_stop_survives_container_restart(self):
        self.auto.inhibit("operator_disarmed")
        self.auto = AutoFollow(self.config, self.path)
        self.assertNotIn("start", self.acquire())
        self.auto.resume()
        self.assertFalse(json.loads(self.path.read_text())["inhibited"])
        self.assertIn("start", self.acquire())

    def test_corrupt_permission_fails_closed(self):
        self.path.write_text("broken")
        self.auto = AutoFollow(self.config, self.path)
        self.assertTrue(self.auto.inhibited)
        self.assertNotIn("start", self.acquire())

    def test_prepare_requires_standing_stationary_and_no_navigation(self):
        for blocker in ("robot_not_available", "robot_not_stationary", "robot_status_stale"):
            self.auto = AutoFollow(self.config, self.path)
            self.assertNotIn("prepare", self.acquire(robot_ready=False, mode=0, prepare_blocker=blocker))
        self.auto = AutoFollow(self.config, self.path)
        self.assertNotIn("prepare", self.acquire(robot_ready=False, mode=1))
        self.auto = AutoFollow(self.config, self.path)
        self.assertIn("prepare", self.acquire(robot_ready=False, mode=0))

    def test_mode_switch_retries_are_bounded_and_feedback_required(self):
        actions = []
        for i in range(150):
            actions.append(self.step(100+i*.1, robot_ready=False, mode=0,
                                     assist_status="native_mode_feedback_timeout"))
        self.assertEqual(actions.count("prepare"), 2)
        self.assertNotIn("start", actions)
        self.assertTrue(self.auto.inhibited)

    def test_pending_request_is_not_repeated(self):
        self.assertNotIn("prepare", self.acquire(robot_ready=False, mode=0,
                          assist_status="awaiting_feedback"))

    def test_target_loss_returns_to_wait_then_reacquires(self):
        self.acquire()
        self.step(102, active=True)
        self.assertIsNone(self.step(104, active=True, target_ok=False))
        self.assertEqual(self.step(107.1, active=True, target_ok=False), "stop_wait")
        self.assertFalse(self.auto.inhibited)
        self.assertIsNone(self.step(108))
        actions=[self.step(108+i*.1) for i in range(12)]
        self.assertIn("start", actions)

    def test_fault_requires_explicit_resume(self):
        self.auto.inhibit("test_robot_state_lost")
        self.assertNotIn("start", self.acquire())

    def test_controller_fault_returns_to_wait_and_reacquires(self):
        self.auto.recover_after_fault(100., "test_rear_alignment_limit")
        self.assertFalse(self.auto.inhibited)
        self.assertIsNone(self.step(100.1))
        self.assertEqual(self.auto.reason, "waiting_reacquisition")
        self.assertIsNone(self.step(103.1, target_ok=False, pair_at=None))
        self.assertFalse(self.auto.await_reacquire)
        actions = [self.step(104+i*.1) for i in range(12)]
        self.assertIn("start", actions)

    def test_side_direction_jitter_is_recoverable(self):
        self.auto.recover_after_fault(100., "test_side_wrong_direction")
        self.assertFalse(self.auto.inhibited)
        self.assertEqual(self.auto.reason, "test_side_wrong_direction")

    def test_unknown_controller_fault_is_not_recoverable(self):
        with self.assertRaises(ValueError):
            self.auto.recover_after_fault(100., "test_robot_state_lost")

    def test_explicit_permissions_and_timing_validation(self):
        with self.assertRaises(ValueError): AutoFollow({"enabled": "true"}, self.path)
        with self.assertRaises(ValueError): AutoFollow({"acquire_seconds": 0}, self.path)
        self.auto = AutoFollow({"enabled": True, "exclusive_control": False}, self.path)
        self.assertNotIn("start", self.acquire())


if __name__ == "__main__":
    unittest.main()
