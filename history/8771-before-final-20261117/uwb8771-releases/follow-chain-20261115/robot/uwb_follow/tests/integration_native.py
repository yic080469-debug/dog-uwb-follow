"""Native mode pipeline test: isolated DDS, synthetic UWB, fake loopback robot."""
import os
import time
import unittest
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
from m20_follow.transport import AXIS, MODE, VELOCITY
from uwb_follow.runtime import ShadowRuntime
from uwb_follow.logging_setup import null_logger


class NativePipelineTest(unittest.TestCase):
    def test_native_mode_and_loss_without_external_monitor(self):
        self.assertNotEqual(int(os.environ.get("ROS_DOMAIN_ID", "0")), 0)
        rclpy.init()
        fake = FakeRobot(native=True)
        config = make_config(control={"control_hz": 20})
        runtime = ShadowRuntime(config, sources={"A": QueueSource(), "B": QueueSource()},
            drain_on_start=False, logger=null_logger(), health_path="/tmp/native-follow-health")
        settings = Settings("127.0.0.1", fake.port, True, True, True, False, 30,
                            "native_assist", True, 1., 2., .1, True)
        fixture = Node("native_fixture")
        executor = SingleThreadedExecutor(); executor.add_node(fixture)
        node = None
        sequence = 0
        def pump(seconds, target=True):
            nonlocal sequence
            end, next_feed = time.monotonic()+seconds, 0
            while time.monotonic()<end:
                if target and time.monotonic() >= next_feed:
                    for name, aid in (("A", 0xAAA2), ("B", 0xAAA3)):
                        runtime.feed_bytes(name, location_bytes(anchor_id=aid, sequence_id=sequence,
                            distance_cm=300, azimuth_deg=0, elevation_deg=0))
                    sequence = (sequence+1)%65536
                    next_feed = time.monotonic()+.025
                executor.spin_once(timeout_sec=.005)
        def call(name):
            client = fixture.create_client(Trigger, "/uwb_follow/"+name)
            deadline = time.monotonic()+5
            while not client.service_is_ready() and time.monotonic()<deadline: pump(.02)
            self.assertTrue(client.service_is_ready())
            future = client.call_async(Trigger.Request())
            while not future.done() and time.monotonic()<deadline: pump(.02)
            self.assertTrue(future.done())
            return future.result()
        try:
            with patch("m20_follow.ros_node.ShadowRuntime", return_value=runtime):
                node = FollowerNode(config, settings)
            executor.add_node(node); pump(1.3)
            self.assertFalse(call("arm").success)
            self.assertTrue(all(cmd[1:] == (0., 0.) for cmd in fake.commands))
            self.assertTrue(call("enable_native_avoidance").success)
            pump(.7)
            self.assertEqual(node.session.assist_status(), "native_avoidance_ready")
            self.assertEqual(fake.mode_requests, [{"Mode": 2}])
            self.assertTrue(call("arm").success)
            self.assertFalse(call("enable_native_avoidance").success)
            pump(1)
            self.assertTrue(any(cmd[1] > .05 for cmd in fake.commands[-6:]))
            self.assertTrue(all(0 <= cmd[1] <= .1 for cmd in fake.commands))
            self.assertIn(AXIS, fake.wire_keys); self.assertNotIn(VELOCITY, fake.wire_keys)
            self.assertFalse(node.monitor_ok(time.monotonic()))
            fake.ooa = 3; pump(.25)
            self.assertTrue(node.gate.armed)
            fake.ooa = 0; pump(.3)
            self.assertFalse(node.gate.armed)
            self.assertTrue(all(cmd[1:] == (0., 0.) for cmd in fake.commands[-3:]))
            fake.ooa = 2; pump(.4)
            self.assertFalse(node.gate.armed)
            self.assertEqual(len(fake.mode_requests), 1)
            self.assertTrue(call("arm").success); pump(.5)
            pump(.6, target=False)
            self.assertTrue(all(cmd[1:] == (0., 0.) for cmd in fake.commands[-3:]))
            pump(.4)
            # Stop ROS ticks while the TCP thread stays alive: watchdog zeros axes.
            time.sleep(.35)
            self.assertTrue(all(cmd[1:] == (0., 0.) for cmd in fake.commands[-2:]))
            pump(.1); self.assertTrue(call("disarm").success); pump(.2)
            self.assertFalse(node.gate.armed)
            print("NATIVE_PIPELINE_OK mode_once normalized_axes ooa_loss target_loss watchdog no_auto_rearm no_local_lidar")
        finally:
            if node: node.close(); node.destroy_node()
            fixture.destroy_node(); executor.shutdown(); rclpy.shutdown(); fake.close()


if __name__ == "__main__": unittest.main()
