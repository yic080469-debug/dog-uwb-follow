"""Humble adapter: ALX -> proposal -> Collision Monitor -> gate -> M20S.

The network-free core remains usable by itself. This executable is the only
motion writer in this stack. It never requests a mode, gait, stand or takeover.
"""
import argparse
import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from lifecycle_msgs.srv import GetState
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from std_srvs.srv import Trigger

from uwb_follow.config import load_config
from uwb_follow.logging_setup import configure_logger
from uwb_follow.runtime import ShadowRuntime
from .gate import ExecutionGate, Proposal
from .settings import load_settings
from .transport import M20Session


class FollowerNode(Node):
    def __init__(self, config, settings):
        super().__init__("follower", namespace="uwb_follow")
        self.settings = settings
        self.config = config
        self.runtime = ShadowRuntime(config, logger=configure_logger("uwb_follow", level=config.logging.level))
        self.session = M20Session(settings.host, settings.port, enabled=settings.enabled)
        self.gate = ExecutionGate(enabled=settings.enabled, exclusive=settings.exclusive,
                                  stop_verified=settings.stop_verified,
                                  max_vx=min(config.control.max_linear_mps, 0.25),
                                  max_wz=min(config.control.max_angular_rps, 0.25))
        self.proposal = self.safe = None
        self.cloud_at = self.monitor_at = -math.inf
        self.monitor_active = False
        self.pending = None
        self.last_state = None
        self.next_log = 0.0
        self.raw_pub = self.create_publisher(Twist, "cmd_vel_raw", 1)
        self.status_pub = self.create_publisher(String, "status", 1)
        self.create_subscription(Twist, "cmd_vel_filtered", self.on_safe, 1)
        self.create_subscription(PointCloud2, "obstacles", self.on_cloud, qos_profile_sensor_data)
        self.client = self.create_client(GetState, "collision_monitor/get_state")
        self.create_service(Trigger, "arm", self.arm)
        self.create_service(Trigger, "disarm", self.disarm)
        try:
            self.runtime.start()
            self.session.start()
        except Exception:
            self.close()
            raise
        self.create_timer(0.25, self.check_monitor)
        self.create_timer(1.0 / config.control.control_hz, self.tick)

    def on_safe(self, msg):
        # A single filter is allowed to publish; fail closed on graph conflicts.
        self.safe = (msg.linear.x, msg.angular.z, time.monotonic())
        if any(abs(x) > 1e-9 for x in (msg.linear.y, msg.linear.z, msg.angular.x, msg.angular.y)):
            self.safe = None

    def on_cloud(self, msg):
        age = (self.get_clock().now().nanoseconds -
               (msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec)) / 1e9
        if msg.header.frame_id == "base_link" and 0 <= age <= 0.2:
            self.cloud_at = time.monotonic()

    def check_monitor(self):
        if self.pending is not None and not self.pending.done():
            # A hung lifecycle request must not prevent future probes forever.
            if time.monotonic() - self.request_at > 0.5:
                self.pending.cancel()
                self.pending = None
            return
        if not self.client.service_is_ready():
            return
        self.request_at = time.monotonic()
        self.pending = self.client.call_async(GetState.Request())
        self.pending.add_done_callback(self.on_monitor)

    def on_monitor(self, future):
        if not future.cancelled() and future.exception() is None:
            self.monitor_active = future.result().current_state.id == 3
            self.monitor_at = time.monotonic()

    def monitor_ok(self, now):
        return (self.settings.sensor_geometry_confirmed and self.monitor_active
                and 0 <= now - self.monitor_at <= 0.6
                and 0 <= now - self.cloud_at <= 0.2
                and self.safe is not None and 0 <= now - self.safe[2] <= 0.2
                and self.count_publishers("cmd_vel_filtered") == 1
                and self.count_publishers("cmd_vel_raw") == 1
                and self.count_publishers("obstacles") == 1)

    def arm(self, request, response):
        now = time.monotonic()
        response.success = self.gate.arm(now, now + self.settings.arm_seconds,
            self.session.state(), self.proposal, self.monitor_ok(now))
        response.message = self.gate.reason
        return response

    def disarm(self, request, response):
        self.gate.disarm("operator_disarmed")
        self.session.set_velocity(0, 0, time.monotonic(), self.session.state().fault_epoch)
        response.success, response.message = True, self.gate.reason
        return response

    def tick(self):
        now = time.monotonic()
        snapshot = self.runtime.tick(now)
        self.proposal = Proposal(snapshot.planned.vx, snapshot.planned.wz, now,
            snapshot.target.updated_at if snapshot.target.updated_at is not None else -math.inf,
            snapshot.target.valid, self.config.calibration_ok)
        msg = Twist()
        msg.linear.x, msg.angular.z = self.proposal.vx, self.proposal.wz
        self.raw_pub.publish(msg)
        state = self.session.state()
        vx, wz = self.gate.decide(now, state, self.proposal, self.safe, self.monitor_ok(now))
        self.session.set_velocity(vx, wz, now, state.fault_epoch)
        observed = (state.mode, state.motion, state.gait, state.hes, state.error)
        if observed != self.last_state:
            self.get_logger().info(json.dumps({"event": "robot_state_change", "previous": self.last_state,
                "current": observed, "fault_epoch": state.fault_epoch, "monotonic": now}))
            self.last_state = observed
        if now >= self.next_log:
            report = {"enabled": self.settings.enabled, "armed": self.gate.armed,
                "reason": self.gate.reason, "target_valid": snapshot.target.valid,
                "target_reason": snapshot.target.reason, "calibrated": self.config.calibration_ok,
                "mode": state.mode, "motion": state.motion, "gait": state.gait,
                "robot_ready": state.ready(now), "monitor_ok": self.monitor_ok(now),
                "candidate": [msg.linear.x, msg.angular.z], "requested": [vx, wz],
                "last_sent": self.session.last_sent, "monotonic": now}
            self.status_pub.publish(String(data=json.dumps(report, allow_nan=False)))
            self.get_logger().info(json.dumps(report))
            self.next_log = now + 1

    def close(self):
        self.gate.disarm("shutdown")
        self.session.close()
        self.runtime.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="/app/config.json")
    parser.add_argument("--execution", default="/app/execution.json")
    parser.add_argument("--ports", default="/app/default_ports.json")
    args, ros_args = parser.parse_known_args()
    config = load_config(args.config)
    settings = load_settings(args.execution, args.ports)
    # Source and execution thresholds must agree on the maximum stale interval.
    if config.control.freshness_ms > 300 or config.control.control_hz < 10:
        raise ValueError("ROS execution requires freshness <=300ms and control >=10Hz")
    rclpy.init(args=ros_args)
    node = None
    try:
        node = FollowerNode(config, settings)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
