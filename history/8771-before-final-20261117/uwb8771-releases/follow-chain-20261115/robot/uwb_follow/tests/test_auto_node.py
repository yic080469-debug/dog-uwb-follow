"""Exercise the actual ROS callbacks with fake chassis I/O; never start ROS."""
import tempfile
import time
import unittest
from pathlib import Path
from types import MethodType, SimpleNamespace
from unittest.mock import Mock, patch

from m20_follow.auto_follow import AutoFollow
from m20_follow.straight_test import StraightTest
from m20_follow.transport import RobotState
from uwb_follow.config import load_config

try:
    from m20_follow.ros_node import FollowerNode
except ImportError:
    FollowerNode = None


@unittest.skipIf(FollowerNode is None, "ROS libraries required; run in isolated Docker test")
class CallbackTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.now = time.monotonic()
        self.state = RobotState(connected=True, mode=2, motion=17, gait=0x1001,
            hes=0, ooa=2, charge=0, sleep=0, error="", basic_at=self.now,
            motion_at=self.now, stationary_since=self.now-1, vx=0., vy=0., wz=0., fault_epoch=5)
        self.node = SimpleNamespace()
        n = self.node
        n.auto_owned_mode = False
        n.auto = AutoFollow({"enabled": True, "exclusive_control": True}, Path(tmp.name)/"stop.json")
        n.auto.first, n.auto.previous = self.now-2, self.now-.1
        n.config = load_config(Path(__file__).resolve().parents[1]/"config.json")
        n.straight = StraightTest(5435, 5435)
        n.straight.bearing_deg = 0.
        n.straight.direction_context = dict(phase="front", pair_at=self.now-.01,
            A_distance_m=2.5, B_distance_m=1.5, A_azimuth_deg=0., A_elevation_deg=0.)
        n.test_target_reason = None
        n.gate = Mock(armed=False)
        n.session = Mock(test_fault=False)
        n.session.state.return_value = self.state
        n.session.assist_status.return_value = "native_avoidance_ready"
        n.session.start_test_control.return_value = True
        n.test_log = Mock()
        n.test_log.begin.return_value = True
        n.test_allowed = lambda: True
        n.get_logger = Mock()
        for name in ("automatic_tick", "prepare_test", "start_test", "start_follow",
                     "test_blockers", "disarm", "auto_resume",
                     "release_auto_owned_mode"):
            setattr(n, name, MethodType(getattr(FollowerNode, name), n))

    def test_front_acquisition_calls_real_start_without_velocity_shortcut(self):
        self.node.automatic_tick(self.now, self.state)
        self.assertTrue(self.node.straight.active)
        self.node.session.start_test_control.assert_called_once()
        self.node.session.set_test_axis.assert_not_called()

    def test_rear_acquisition_uses_existing_turn_controller(self):
        self.node.straight.direction_context.update(phase="rear", A_distance_m=1.5, B_distance_m=2.5)
        self.node.test_target_reason = "test_target_behind"
        self.node.automatic_tick(self.now, self.state)
        self.assertTrue(self.node.straight.active)
        self.assertEqual(self.node.straight.fraction, 0.)

    def test_missing_target_never_prepares_or_starts(self):
        self.node.test_target_reason = "test_front_rear_unavailable"
        self.node.straight.direction_context.update(phase="unavailable")
        self.node.automatic_tick(self.now, self.state)
        self.assertFalse(self.node.straight.active)
        self.node.session.request_assist.assert_not_called()

    def test_manual_stop_wins_over_subsequent_automatic_tick(self):
        n = self.node
        n.disarm(None, SimpleNamespace())
        n.automatic_tick(self.now, self.state)
        self.assertFalse(n.straight.active)
        self.assertTrue(n.auto.inhibited)
        n.session.start_test_control.assert_not_called()

    def test_auxiliary_request_keeps_stationarity_check(self):
        from dataclasses import replace
        state = replace(self.state, mode=0, ooa=0)
        self.node.session.request_assist.return_value = True, "native_mode_requested"
        self.node.automatic_tick(self.now, state)
        self.node.session.request_assist.assert_called_once_with(self.now, require_stationary=True)
        self.assertFalse(self.node.straight.active)

    def test_long_target_loss_stops_without_operator_lock(self):
        self.node.straight.active = True
        self.node.auto.last_good = self.now-6
        self.node.test_target_reason = "test_front_rear_unavailable"
        self.node.straight.direction_context.update(phase="unavailable")
        self.node.automatic_tick(self.now, self.state)
        self.assertFalse(self.node.straight.active)
        self.assertFalse(self.node.auto.inhibited)
        self.node.session.stop_test.assert_called_once()

    def test_logging_failure_inhibits_automatic_retry(self):
        self.node.test_log.begin.return_value = False
        self.node.automatic_tick(self.now, self.state)
        self.assertFalse(self.node.straight.active)
        self.assertTrue(self.node.auto.inhibited)

    def test_emergency_stop_before_start_requires_resume(self):
        from dataclasses import replace
        self.node.automatic_tick(self.now, replace(self.state, hes=1))
        self.assertTrue(self.node.auto.inhibited)
        self.assertFalse(self.node.straight.active)

    def test_mode_takeover_after_target_loss_is_not_overridden(self):
        from dataclasses import replace
        self.node.auto_owned_mode = True
        self.node.straight.active = True
        self.node.automatic_tick(self.now, replace(self.state, mode=0))
        self.assertFalse(self.node.auto.inhibited)
        self.node.session.request_assist.assert_not_called()

