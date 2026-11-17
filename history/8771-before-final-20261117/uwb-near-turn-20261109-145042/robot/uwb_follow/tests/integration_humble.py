"""Run inside the Humble image on an isolated ROS_DOMAIN_ID.

Uses the real Collision Monitor executable and official transport worker with
a loopback fake robot. UART observations and obstacles are synthetic; this
test never connects to a real chassis or serial port.
"""
import json
import os
import socket
import subprocess
import tempfile
import threading
import time
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from std_srvs.srv import Trigger
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.msg import Transition

from helpers import QueueSource, location_bytes, make_config
from m20_follow.ros_node import FollowerNode
from m20_follow.cloud_filter import CloudFilter
from m20_follow.settings import Settings
from m20_follow.transport import Decoder, VELOCITY, AXIS, MODE, encode
from uwb_follow.runtime import ShadowRuntime
from uwb_follow.logging_setup import null_logger


class FakeRobot:
    def __init__(self, native=False):
        self.sock = socket.socket()
        self.sock.bind(("127.0.0.1", 0))
        self.sock.listen(1)
        self.port = self.sock.getsockname()[1]
        self.commands = []
        self.native = native
        self.mode = 0 if native else 1
        self.ooa = 0
        self.wz = 0.
        self.mode_requests = []
        self.wire_keys = []
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        conn, _ = self.sock.accept()
        conn.settimeout(.01)
        decoder = Decoder()
        next_report = 0
        try:
            while not self.stop.is_set():
                now = time.monotonic()
                if now >= next_report:
                    conn.sendall(encode(0x100064, 0xf00000, {"BasicStatus": {
                        "ControlUsageMode": self.mode, "Gait": 0x1001 if self.native else 0x3002,
                        "HES": 0, "OOA": self.ooa, "Charge": 0, "Sleep": 0}}))
                    conn.sendall(encode(0x100001, 0xf00000, {"MotionStatus": {
                        "MotionState": 17, "LinearX": 0., "LinearY": 0., "AngularZ": self.wz}}))
                    next_report = now + .05
                try:
                    data = conn.recv(65536)
                except socket.timeout:
                    continue
                if not data:
                    break
                for msg in decoder.feed(data):
                    key = (msg["Type"], msg["Command"])
                    self.wire_keys.append(key)
                    if key == MODE:
                        self.mode_requests.append(msg["Items"])
                        if self.native and msg["Items"] == {"Mode": 2}:
                            self.mode, self.ooa = 2, 1
                    if key in (VELOCITY, AXIS):
                        self.commands.append((time.monotonic(), msg["Items"]["X"], msg["Items"]["Yaw"]))
        except OSError:
            pass
        finally:
            conn.close()

    def close(self):
        self.stop.set()
        self.thread.join(2)
        self.sock.close()


class PipelineTest(unittest.TestCase):
    def test_cloud_filter_and_invalid_samples(self):
        rclpy.init()
        node = CloudFilter()
        fixture = Node("cloud_filter_fixture")
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.add_node(fixture)
        received = []
        fixture.create_subscription(point_cloud2.PointCloud2, "/uwb_follow/obstacles",
                                    received.append, qos_profile_sensor_data)
        def spin(seconds):
            end = time.monotonic()+seconds
            while time.monotonic()<end:
                executor.spin_once(timeout_sec=.01)
        def message(points, age=0):
            stamp = fixture.get_clock().now().to_msg()
            stamp.sec -= age
            return point_cloud2.create_cloud_xyz32(Header(frame_id="base_link", stamp=stamp), points)
        try:
            spin(.3)
            node.receive(message([(0.,0.,.2),(.8,.4,.2),(2.,0.,-.6),(2.,0.,.2)]))
            spin(.1)
            self.assertEqual(len(received), 1)
            self.assertEqual(received[0].width, 2)
            node.receive(message([(float("nan"),0.,.2)]))
            node.receive(message([(2.,0.,.2)], age=2))
            spin(.1)
            self.assertEqual(len(received), 1)
        finally:
            node.destroy_node()
            fixture.destroy_node()
            executor.shutdown()
            rclpy.shutdown()

    def test_real_monitor_and_loopback_chassis(self):
        if not os.environ.get("ROS_DOMAIN_ID") or int(os.environ["ROS_DOMAIN_ID"]) == 0:
            self.fail("use an isolated nonzero ROS_DOMAIN_ID for synthetic integration")
        root = Path(__file__).resolve().parents[1]
        log = tempfile.TemporaryFile(mode="w+")
        proc = subprocess.Popen(["ros2", "run", "nav2_collision_monitor", "collision_monitor",
            "--ros-args", "-r", "__ns:=/uwb_follow", "--params-file", str(root/"collision_monitor.yaml")],
            stdout=log, stderr=subprocess.STDOUT)
        rclpy.init()
        fake = FakeRobot()
        config = make_config(control={"control_hz": 20})
        runtime = ShadowRuntime(config, sources={"A": QueueSource(), "B": QueueSource()},
            drain_on_start=False, logger=null_logger(), health_path="/tmp/integration-follow-health")
        node = None
        fixture = Node("follow_fixture")
        executor = SingleThreadedExecutor()
        executor.add_node(fixture)
        try:
            with patch("m20_follow.ros_node.ShadowRuntime", return_value=runtime):
                node = FollowerNode(config, Settings("127.0.0.1", fake.port, True, True, True, True, 30))
            executor.add_node(node)
            cloud_pub = fixture.create_publisher(point_cloud2.PointCloud2, "/uwb_follow/obstacles", qos_profile_sensor_data)
            life = fixture.create_client(ChangeState, "/uwb_follow/collision_monitor/change_state")
            seq = 0

            def pump(seconds, points=(), target=True, cloud=True):
                nonlocal seq
                end, next_feed = time.monotonic()+seconds, 0
                while time.monotonic() < end:
                    if time.monotonic() >= next_feed:
                        if target:
                            for name, aid in (("A", 0xAAA2), ("B", 0xAAA3)):
                                runtime.feed_bytes(name, location_bytes(anchor_id=aid, sequence_id=seq,
                                    distance_cm=300, azimuth_deg=0, elevation_deg=0))
                            seq = (seq+1)%65536
                        if cloud:
                            cloud_pub.publish(point_cloud2.create_cloud_xyz32(
                                Header(frame_id="base_link", stamp=fixture.get_clock().now().to_msg()), list(points)))
                        next_feed = time.monotonic()+.025
                    executor.spin_once(timeout_sec=.005)

            def call(client, req):
                deadline = time.monotonic()+8
                while not client.service_is_ready() and time.monotonic()<deadline:
                    pump(.05)
                self.assertTrue(client.service_is_ready())
                future = client.call_async(req)
                while not future.done() and time.monotonic()<deadline:
                    pump(.02)
                self.assertTrue(future.done())
                return future.result()

            for transition in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
                request = ChangeState.Request()
                request.transition.id = transition
                self.assertTrue(call(life, request).success)
            pump(1.2)
            arm = fixture.create_client(Trigger, "/uwb_follow/arm")
            self.assertTrue(call(arm, Trigger.Request()).success)
            pump(.8)
            self.assertTrue(any(c[1] > .05 for c in fake.commands[-8:]))
            # Real monitor must stop on one obstacle in its stop polygon.
            pump(.4, points=[(.8, .4, .2)])
            self.assertTrue(all(c[1:] == (0., 0.) for c in fake.commands[-3:]))
            pump(.5)
            self.assertTrue(any(c[1] > 0 for c in fake.commands[-3:]))
            # Missing UWB stops without retaining a previous target.
            pump(.6, target=False)
            self.assertTrue(all(c[1:] == (0., 0.) for c in fake.commands[-3:]))
            pump(.5)
            # Humble alone does not stop on stale sources: our gate must.
            pump(.5, cloud=False)
            self.assertFalse(node.gate.armed)
            self.assertTrue(all(c[1:] == (0., 0.) for c in fake.commands[-3:]))
            pump(.5)
            self.assertTrue(call(arm, Trigger.Request()).success)
            pump(.5)
            fake.mode = 0
            pump(.3)
            self.assertFalse(node.gate.armed)
            self.assertTrue(all(c[1:] == (0., 0.) for c in fake.commands[-3:]))
            fake.mode = 1
            pump(.4)
            self.assertFalse(node.gate.armed)
            self.assertTrue(all(c[1:] == (0., 0.) for c in fake.commands[-3:]))
            print("HUMBLE_PIPELINE_OK obstacle_stop target_timeout sensor_timeout mode_loss no_auto_rearm")
        finally:
            if node:
                node.close()
                node.destroy_node()
            fixture.destroy_node()
            executor.shutdown()
            rclpy.shutdown()
            fake.close()
            proc.terminate()
            try:
                proc.wait(5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
            log.seek(0)
            print(log.read()[-3000:])
            log.close()


if __name__ == "__main__":
    unittest.main()
