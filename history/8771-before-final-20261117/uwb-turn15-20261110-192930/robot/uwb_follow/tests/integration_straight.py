"""Actual ROS services and TCP sender; isolated DDS and loopback fake chassis."""
import os
import time
import unittest
import json
from pathlib import Path
from dataclasses import replace
from unittest.mock import patch

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger

from helpers import QueueSource, location_bytes, make_config
from integration_humble import FakeRobot
from m20_follow.ros_node import FollowerNode
from m20_follow.settings import Settings
from m20_follow.transport import AXIS, VELOCITY
from uwb_follow.runtime import ShadowRuntime
from uwb_follow.logging_setup import null_logger


class StraightPipelineTest(unittest.TestCase):
    def test_straight_commissioning_with_calibration_and_si_execution_still_disabled(self):
        self.assertNotEqual(int(os.environ.get("ROS_DOMAIN_ID", "0")), 0)
        rclpy.init()
        fake = FakeRobot(native=True)
        config = make_config(control={"control_hz": 20})
        config = replace(config, anchors=tuple(replace(a, calibrated=False) for a in config.anchors),
                         calibration=replace(config.calibration, calibrated=False, distance_is_slant=None))
        runtime = ShadowRuntime(config, sources={"A": QueueSource(), "B": QueueSource()},
            drain_on_start=False, logger=null_logger(), health_path="/tmp/straight-follow-health")
        settings = Settings("127.0.0.1", fake.port, False, False, False, False, 30,
                            avoidance_backend="native_assist", straight_test_enabled=True)
        fixture = Node("straight_fixture")
        executor = SingleThreadedExecutor()
        executor.add_node(fixture)
        node, sequence = None, 0
        bearing = [0]
        range_cm = [300]
        rear_delta_cm = [50]
        rear_live = [True]
        def pump(seconds, target=True):
            nonlocal sequence
            end, next_feed = time.monotonic()+seconds, 0
            while time.monotonic()<end:
                if target and time.monotonic() >= next_feed:
                    runtime.feed_bytes("B", location_bytes(anchor_id=0xAAA3, sequence_id=sequence,
                        distance_cm=range_cm[0], azimuth_deg=bearing[0], elevation_deg=0))
                    if rear_live[0]:
                        runtime.feed_bytes("A", location_bytes(anchor_id=0xAAA2, sequence_id=sequence,
                            distance_cm=range_cm[0]+rear_delta_cm[0], azimuth_deg=0, elevation_deg=0))
                    sequence = (sequence+1)%65536
                    next_feed = time.monotonic()+.025
                executor.spin_once(timeout_sec=.005)
        def call(name):
            client = fixture.create_client(Trigger, "/uwb_follow/"+name)
            deadline = time.monotonic()+5
            while not client.service_is_ready() and time.monotonic()<deadline:
                pump(.02)
            self.assertTrue(client.service_is_ready())
            future = client.call_async(Trigger.Request())
            while not future.done() and time.monotonic()<deadline:
                pump(.01)
            self.assertTrue(future.done())
            result = future.result()
            fixture.destroy_client(client)
            return result
        def start():
            self.assertTrue(call("prepare_test").success)
            pump(.1)
            started = call("start_test")
            self.assertTrue(started.success, started.message)
            self.assertTrue(call("heartbeat_test").success)
        try:
            with patch("m20_follow.ros_node.ShadowRuntime", return_value=runtime):
                node = FollowerNode(config, settings)
            executor.add_node(node)
            pump(1.2)
            self.assertFalse(call("start_test").success)
            self.assertFalse(call("enable_native_avoidance").success)
            self.assertTrue(call("prepare_test").success)
            self.assertTrue(call("enable_native_avoidance").success)
            pump(.8)
            # In mode 0 each fake telemetry report advances the fault epoch.
            # An intervening report may correctly reject a queued mode request.
            # Re-issue explicitly in this isolated fixture, never bypass the guard.
            for _ in range(3):
                if node.session.assist_status() != "mode_request_expired":
                    break
                self.assertTrue(call("enable_native_avoidance").success)
                pump(.8)
            self.assertEqual(len(fake.commands), 0)  # prepare/mode request never moves
            self.assertFalse(call("arm").success)
            started = call("start_follow")
            self.assertTrue(started.success, started.message)
            log_name, heartbeat = node.test_log.name, node.straight.heartbeat_at
            repeated = call("start_follow")
            self.assertTrue(repeated.success)
            self.assertEqual(repeated.message, "already_running")
            self.assertEqual(node.test_log.name, log_name)
            self.assertEqual(node.straight.heartbeat_at, heartbeat)
            pump(.2)
            self.assertTrue(fake.commands)
            self.assertIsNone(node.straight.until)
            self.assertIsNone(node.straight.duration)
            self.assertTrue(node.session._test_unbounded)
            self.assertTrue(all(c[1:] == (0., 0.) for c in fake.commands))
            # Run the real adaptive policy with NO browser heartbeat. Constant
            # range plus chassis translation means the beacon is pacing it.
            fake.vx = .25
            pump(1.3)
            self.assertGreaterEqual(node.straight.forward.detail["desired_fraction"], .45)
            slow = node.straight.fraction
            self.assertGreater(slow, 0)
            self.assertTrue(node.straight.active)
            fake.vx = .8
            pump(1.3)
            self.assertGreaterEqual(node.straight.fraction, slow)
            self.assertGreaterEqual(node.straight.forward.detail["desired_fraction"], .45)
            fake.vx = 0.
            pump(2.5)
            self.assertGreater(node.straight.fraction, 0)
            self.assertEqual(node.straight.forward.detail["phase"], "catching_up")
            self.assertEqual(node.straight.forward.detail["target_speed_mps"], 0)
            # Simulate ego-motion closing the gap to a stationary beacon.
            fake.vx = .5
            for cm in range(295, 114, -5):
                range_cm[0] = cm
                pump(.1)
            fake.vx = 0.
            pump(2.5)
            self.assertEqual(node.straight.fraction, 0)
            self.assertTrue(node.straight.active)
            range_cm[0] = 300
            pump(1.5)
            self.assertGreater(time.monotonic()-node.straight.heartbeat_at, 4.)
            # The remainder isolates established turn/proximity/fault contracts
            # with a synthetic speed demand. Adaptive behavior is checked above.
            node.straight.forward.step = lambda *args: .3
            pump(.35)
            self.assertTrue(any(c[1] > .02 for c in fake.commands))
            self.assertTrue(all(0 <= c[1] <= .9 and c[2] == 0 for c in fake.commands))
            # B still reports zero bearing while A becomes nearer: both axes must stop.
            rear_delta_cm[0] = -50
            for _ in range(4):
                self.assertTrue(call("heartbeat_test").success)
                pump(.25)
            self.assertTrue(node.straight.active)
            self.assertEqual(node.straight.reason, "test_rear_turning")
            self.assertTrue(all(c[1] == 0 for c in fake.commands[-3:]))
            self.assertTrue(any(c[2] == .9 for c in fake.commands[-3:]))
            # A stable false front/zero bearing at 98 degrees must not release X.
            for heading in (.7, 1.4, 1.71):
                fake.yaw = heading
                self.assertTrue(call("heartbeat_test").success)
                pump(.1)
            rear_delta_cm[0] = 50
            for _ in range(5):
                self.assertTrue(call("heartbeat_test").success)
                pump(.25)
                self.assertEqual(node.straight.fraction, 0)
            self.assertEqual(node.straight.reason, "test_rear_turning")
            self.assertFalse(node.straight.rear_turn.alignment)
            self.assertEqual(node.straight.yaw_fraction, .9)
            rear_delta_cm[0] = -50
            # Complete the measured half turn without jumping or reversing yaw.
            for i in range(18, 33):
                fake.yaw = i*.1
                self.assertTrue(call("heartbeat_test").success)
                pump(.05)
                self.assertEqual(node.straight.fraction, 0)
            self.assertEqual(node.straight.rear_turn.detail["phase"], "await_front")
            rear_delta_cm[0] = 50
            bearing[0] = -20
            for _ in range(7):
                self.assertTrue(call("heartbeat_test").success)
                pump(.25)
                self.assertEqual(node.straight.fraction, 0)
            self.assertEqual(node.straight.reason, "test_rear_aligning")
            self.assertTrue(any(c[1:] == (0., -.5) for c in fake.commands[-3:]))
            fake.yaw -= .3
            # Enter +/-5 once, then jitter across that old strict threshold.
            # Hold must stay at zero and finish without alternating turn commands.
            bearing[0] = 2
            self.assertTrue(call("heartbeat_test").success)
            pump(.15)
            for angle in (7, -8, 6, -7, 4, 0):
                bearing[0] = angle
                self.assertTrue(call("heartbeat_test").success)
                pump(.1)
                if node.straight.rear_turn.detail is not None:
                    self.assertEqual(node.straight.fraction, 0)
                    self.assertEqual(node.straight.yaw_fraction, 0)
            bearing[0] = 0
            self.assertIsNone(node.straight.rear_turn.detail)
            self.assertEqual(node.straight.last_rear_turn["stop_reason"], "test_rear_turn_complete")
            self.assertGreater(node.straight.fraction, 0)
            rear_live[0] = False
            for _ in range(3):
                self.assertTrue(call("heartbeat_test").success)
                pump(.25)
            self.assertEqual(node.straight.target_wait_reason, "test_front_rear_unavailable")
            self.assertTrue(all(c[1:] == (0., 0.) for c in fake.commands[-3:]))
            rear_live[0] = True
            for _ in range(5):
                self.assertTrue(call("heartbeat_test").success)
                pump(.25)
            self.assertGreater(node.straight.fraction, 0)
            # Lifting can change range abruptly: zero first, then validate new frames.
            range_cm[0] = 380
            self.assertTrue(call("heartbeat_test").success)
            pump(.12)
            self.assertTrue(node.straight.active)
            self.assertEqual(node.straight.reason, "test_waiting_target")
            self.assertTrue(all(c[1:] == (0., 0.) for c in fake.commands[-1:]))
            self.assertTrue(call("heartbeat_test").success)
            for _ in range(4):
                self.assertTrue(call("heartbeat_test").success)
                pump(.25)
            self.assertTrue(node.straight.active)
            self.assertEqual(node.straight.range_detail["phase"], "recovered")
            self.assertGreater(node.straight.fraction, 0)
            bearing[0] = 90
            fake.wz = .436
            self.assertTrue(call("heartbeat_test").success)
            pump(.25)
            self.assertTrue(any(c[1] > 0 and c[2] == .5 for c in fake.commands[-3:]))
            for _ in range(3):
                self.assertTrue(call("heartbeat_test").success)
                pump(.25)
            self.assertEqual(node.straight.turn.detail["phase"], "turning")
            self.assertTrue(all(c[1] > 0 and c[2] == .5 for c in fake.commands[-2:]))
            self.assertTrue(node.straight.active)
            # Re-plan at the next segment boundary without zeroing either axis.
            bearing[0] = -90
            for _ in range(4):
                self.assertTrue(call("heartbeat_test").success)
                pump(.25)
            self.assertTrue(any(c[1] > 0 and c[2] == -.5 for c in fake.commands[-3:]))
            fake.wz = -.436
            self.assertTrue(call("heartbeat_test").success)
            pump(.2)
            self.assertTrue(node.straight.active)
            self.assertFalse(node.session.test_fault)
            self.assertGreater(abs(node.session.state().wz), .3)
            bearing[0] = -91
            self.assertTrue(call("heartbeat_test").success)
            pump(.2)
            self.assertTrue(node.straight.active)
            self.assertEqual(node.straight.reason, "test_waiting_target")
            self.assertTrue(all(c[1:] == (0., 0.) for c in fake.commands[-2:]))
            bearing[0] = 0
            fake.wz = 0.
            for _ in range(4):
                self.assertTrue(call("heartbeat_test").success)
                pump(.25)
            self.assertTrue(call("heartbeat_test").success)
            pump(.2)
            self.assertTrue(any(c[1] > 0 and c[2] == 0 for c in fake.commands[-3:]))
            self.assertTrue(all(0 <= c[1] <= .9 and abs(c[2]) <= .9 and (abs(c[2]) <= .5 or c[1] == 0) for c in fake.commands))
            # Keep the browser lease live while testing target loss independently.
            self.assertTrue(call("heartbeat_test").success)
            pump(.6, target=False)
            self.assertTrue(node.straight.active)
            self.assertEqual(node.straight.reason, "test_waiting_target")
            self.assertTrue(all(c[1:] == (0., 0.) for c in fake.commands[-2:]))
            for _ in range(4):
                self.assertTrue(call("heartbeat_test").success)
                pump(.25)
            self.assertTrue(node.straight.active)
            self.assertIsNone(node.straight.target_wait_reason)
            self.assertTrue(any(c[1] > 0 for c in fake.commands[-3:]))
            self.assertTrue(call("disarm").success)
            pump(1.1)
            self.assertFalse(node.straight.active)
            self.assertTrue(all(c[1:] == (0., 0.) for c in fake.commands[-2:]))
            late = call("heartbeat_test")
            self.assertFalse(late.success)
            self.assertEqual(late.message, "operator_disarmed")
            first_rows = [json.loads(line) for line in (node.test_log.directory/node.test_log.name).read_text().splitlines()]
            self.assertTrue(any(row.get("last_wire", {}).get("yaw", 0) > 0
                                for row in first_rows if row.get("last_wire")))
            self.assertTrue(any(row.get("last_wire", {}).get("yaw", 0) < 0
                                for row in first_rows if row.get("last_wire")))
            self.assertTrue(any(row.get("turn_segment", {}).get("phase") == "turning"
                                for row in first_rows if row.get("turn_segment")))
            self.assertFalse(any(row.get("turn_segment", {}).get("phase") == "settling"
                                 for row in first_rows if row.get("turn_segment")))
            self.assertTrue(all("yaw_rad" in row["robot"]
                                for row in first_rows if row.get("event") == "sample"))
            start()
            pump(.25)
            self.assertTrue(call("disarm").success)
            pump(1.1)
            self.assertFalse(node.straight.active)
            self.assertTrue(all(c[1:] == (0., 0.) for c in fake.commands[-2:]))
            rows = [json.loads(line) for line in (node.test_log.directory/node.test_log.name).read_text().splitlines()]
            self.assertEqual(rows[0]["event"], "start")
            self.assertEqual(rows[-1]["event"], "end")
            self.assertEqual(rows[-1]["reason"], "operator_disarmed")
            self.assertEqual(rows[-2]["last_wire"]["yaw"], 0)
            # Start with measured speeds above all former thresholds.
            fake.vx, fake.vy, fake.wz = .8, .2, .4
            # Near-range targets advance while turning and zero only yaw when aligned.
            range_cm[0] = 75
            bearing[0] = 30
            pump(1.4)
            start()
            first_near_command = len(fake.commands)
            pump(.25)
            self.assertTrue(any(c[1] > 0 and c[2] == .5 for c in fake.commands[first_near_command:]))
            for _ in range(4):
                self.assertTrue(call("heartbeat_test").success)
                pump(.25)
            self.assertTrue(node.straight.active)
            self.assertTrue(all(c[1] > 0 for c in fake.commands[first_near_command:]))
            bearing[0] = 0
            for _ in range(8):
                self.assertTrue(call("heartbeat_test").success)
                pump(.25)
            self.assertTrue(node.straight.active)
            self.assertTrue(any(c[1] > 0 and c[2] == 0 for c in fake.commands[-3:]))
            self.assertTrue(all(0 <= c[1] <= .3 for c in fake.commands[first_near_command:]))
            # Proximity overrides both continuous forward and turning at the boundary.
            range_cm[0] = 50
            bearing[0] = 30
            for _ in range(4):
                self.assertTrue(call("heartbeat_test").success)
                pump(.25)
            self.assertTrue(node.straight.active)
            self.assertEqual(node.straight.reason, "test_distance_stop")
            self.assertTrue(all(c[1:] == (0., 0.) for c in fake.commands[-3:]))
            range_cm[0] = 51
            for _ in range(4):
                self.assertTrue(call("heartbeat_test").success)
                pump(.25)
            self.assertTrue(any(c[1] > 0 and c[2] == .5 for c in fake.commands[-3:]))
            self.assertTrue(call("disarm").success)
            range_cm[0] = 300
            bearing[0] = 0
            fake.vx, fake.vy, fake.wz = 0., 0., 0.
            pump(1.4)
            start()
            pump(.25)
            fake.ooa = 0
            pump(.25)
            self.assertFalse(node.straight.active)
            self.assertTrue(all(c[1:] == (0., 0.) for c in fake.commands[-2:]))
            fake.ooa = 2
            pump(.8)
            start()
            pump(.25)
            time.sleep(.35)  # frozen ROS loop: TCP thread independently stops
            self.assertTrue(all(c[1:] == (0., 0.) for c in fake.commands[-2:]))
            pump(.15)
            self.assertFalse(node.straight.active)
            self.assertFalse(config.calibration_ok)
            self.assertFalse(node.gate.armed)
            self.assertFalse(node.settings.enabled)
            self.assertIsNone(node.session.last_sent)  # SI speed is unknown for axis test
            self.assertIn(AXIS, fake.wire_keys)
            self.assertNotIn(VELOCITY, fake.wire_keys)
            # Side search: reliable left history, ambiguous ranges, X stays zero.
            bearing[0] = 50
            rear_delta_cm[0] = 50
            pump(1.2)
            start()
            for _ in range(2):
                self.assertTrue(call("heartbeat_test").success)
                pump(.25)
            bearing[0] = 70
            self.assertTrue(call("heartbeat_test").success)
            pump(.15)
            self.assertEqual(node.straight.reason, "test_side_searching")
            self.assertEqual(node.straight.fraction, 0)
            rear_delta_cm[0] = 0
            # A sudden range seam first pauses the active search, then stable
            # fresh pairs authorize resuming its remaining angle budget.
            for _ in range(5):
                self.assertTrue(call("heartbeat_test").success)
                pump(.2)
            self.assertEqual(node.straight.reason, "test_side_searching")
            self.assertTrue(all(c[1] == 0 for c in fake.commands[-3:]))
            self.assertTrue(any(c[2] == .5 for c in fake.commands[-3:]))
            for _ in range(4):
                fake.yaw += .15
                self.assertTrue(call("heartbeat_test").success)
                pump(.1)
                self.assertEqual(node.straight.fraction, 0)
            rear_delta_cm[0] = 50
            bearing[0] = 0
            for _ in range(10):
                self.assertTrue(call("heartbeat_test").success)
                pump(.25)
            self.assertIsNone(node.straight.side_search.detail)
            self.assertEqual(node.straight.last_side_search["stop_reason"], "test_side_search_complete")
            self.assertGreater(node.straight.fraction, 0)
            self.assertTrue(call("disarm").success)
            # Right search continues beyond 90 degrees and finishes only on beacon alignment.
            bearing[0] = -50
            pump(.8)
            start()
            for _ in range(2):
                self.assertTrue(call("heartbeat_test").success)
                pump(.25)
            rear_delta_cm[0] = 0
            for _ in range(2):
                self.assertTrue(call("heartbeat_test").success)
                pump(.2)
            self.assertEqual(node.straight.yaw_fraction, -.5)
            # Wait for measured feedback, not an assumed count of asynchronous
            # fake telemetry packets. Keep a bounded progress budget.
            for _ in range(12):
                self.assertTrue(call("heartbeat_test").success)
                fake.yaw -= .2
                pump(.15)
                self.assertEqual(node.straight.fraction, 0)
                if node.straight.side_search.detail["travel_deg"] > 100:
                    break
            self.assertTrue(node.straight.active)
            self.assertEqual(node.straight.reason, "test_side_searching")
            self.assertGreater(node.straight.side_search.detail["travel_deg"], 90)
            self.assertEqual(node.straight.fraction, 0)
            rear_delta_cm[0], bearing[0] = 50, -20
            for _ in range(9):
                pump(.2)
                self.assertEqual(node.straight.fraction, 0)
            self.assertEqual(node.straight.reason, "test_side_aligning")
            fake.yaw -= .15
            bearing[0] = 0
            pump(1.)
            self.assertIsNone(node.straight.side_search.detail)
            self.assertEqual(node.straight.last_side_search["stop_reason"], "test_side_search_complete")
            self.assertGreater(node.straight.fraction, 0)
            self.assertTrue(call("disarm").success)
            pump(.2)
            self.assertTrue(all(c[1:] == (0., 0.) for c in fake.commands[-3:]))
            side_rows = [json.loads(line) for line in (node.test_log.directory/node.test_log.name).read_text().splitlines()]
            self.assertTrue(any((row.get("side_search") or {}).get("travel_deg", 0) > 90 for row in side_rows))
            self.assertTrue(any((row.get("last_side_search") or {}).get("stop_reason") == "test_side_search_complete"
                                for row in side_rows))
            rear_delta_cm[0], bearing[0] = 50, 0
            pump(1.2)
            blocked_directory = node.test_log.directory/"not-a-directory"
            blocked_directory.write_text("fixture")
            node.test_log.directory = blocked_directory
            self.assertTrue(call("prepare_test").success)
            denied = call("start_follow")
            self.assertFalse(denied.success)
            self.assertEqual(denied.message, "test_log_unavailable")
            self.assertFalse(node.straight.active)
            print("B_FOLLOW_PIPELINE_OK continuous_segments forward_while_turning near_forward proximity_stop rear_fast_turn no_early_front_capture front_alignment jitter_handover side_edge_search side_search_recovery side_search_past90_aligned rear_loss deadband explicit_prepare no_browser adaptive_speed target_loss disarm ooa_loss watchdog")
        finally:
            if node:
                node.close()
                node.destroy_node()
            fixture.destroy_node()
            executor.shutdown()
            rclpy.shutdown()
            fake.close()


if __name__ == "__main__":
    unittest.main()
