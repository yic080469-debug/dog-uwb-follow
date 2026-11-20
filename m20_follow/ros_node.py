"""ALX -> gate -> M20S native assist, or optional legacy Collision Monitor.

The network-free core remains usable by itself. This executable is the only
motion writer in this stack. Mode=2 requests require an explicit Trigger,
exclusive control confirmation; commissioning follows its own speed policy.
"""
import argparse
import json
import math
import time
import os
from pathlib import Path
from types import SimpleNamespace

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
from .straight_test import StraightTest, TEST_MAX_BEARING_DEG
from .approach_turn import (FORWARD_TURN_DEADBAND_DEG, MIN_ANGLE_RAD, MAX_ANGLE_RAD, ANGLE_GAIN, MAX_RAD_S,
                            WAIT_AFTER_COMMAND_S)
from .front_rear import FrontRearGuard, FRONT_REAR_MARGIN_M
from .test_log import TestLog
from .adaptive_forward import FOLLOW_DISTANCE_M, CATCHUP_ENTER_M, MIN_MOVING_FORWARD_FRACTION
from .rear_turn import REAR_FAST_FRACTION, REAR_SLOW_FRACTION, REAR_SLOW_AT_DEG
from .auto_follow import AutoFollow, stand_target
from .tracking_continuity import TrackingContinuity
from .follow_mode import FollowMode
from .range_filter import FollowRangeFilter
from .proximity import ProximityGuard


class FollowerNode(Node):
    def __init__(self, config, settings):
        super().__init__("follower", namespace="uwb_follow")
        self.settings = settings
        self.config = config
        front = next(a for a in config.anchors if a.name == "B")
        rear = next(a for a in config.anchors if a.name == "A")
        self.range_filter = FollowRangeFilter({'A': rear.anchor_id, 'B': front.anchor_id}, config.target.tag_id)
        self.proximity = ProximityGuard({'A': rear.anchor_id, 'B': front.anchor_id}, config.target.tag_id)
        self.front_rear = FrontRearGuard(front, rear, config.target.tag_id)
        self.continuity = TrackingContinuity()
        self.straight = StraightTest(front.anchor_id, config.target.tag_id)
        self.test_log = TestLog()
        auto_config = json.loads(Path(os.environ.get("UWB_AUTO_CONFIG", "/app/auto_follow.json")).read_text())
        self.auto = AutoFollow(auto_config, os.environ.get("UWB_AUTO_STATE", "/app/auto_state/stop.json"))
        self.follow_mode = FollowMode(os.environ.get(
            "UWB_FOLLOW_MODE_STATE", str(self.auto.path.with_name("follow_mode.json"))))
        self.auto.follow_mode = self.straight.follow_mode = self.follow_mode.value
        self.straight.follow_gait = self.follow_mode.gait
        # Verify persistence before allowing any automatically initiated motion.
        self.auto._save()
        self.auto_owned_mode = False
        self.test_target_reason, self.test_distance = "test_tag_unavailable", None
        self.runtime = ShadowRuntime(config, logger=configure_logger("uwb_follow", level=config.logging.level))
        self.session = M20Session(settings.host, settings.port, enabled=settings.enabled, settings=settings)
        self.session.follow_mode = self.follow_mode.value
        self.session.follow_gait = self.follow_mode.gait
        self.gate = ExecutionGate(enabled=settings.enabled, exclusive=settings.exclusive,
                                  stop_verified=settings.stop_verified,
                                  max_vx=min(config.control.max_linear_mps, 0.25),
                                  max_wz=min(config.control.max_angular_rps, 0.25), native=settings.native)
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
        self.create_service(Trigger, "enable_native_avoidance", self.enable_native)
        self.create_service(Trigger, "prepare_test", self.prepare_test)
        self.create_service(Trigger, "start_test", self.start_test)
        self.create_service(Trigger, "start_follow", self.start_follow)
        self.create_service(Trigger, "heartbeat_test", self.heartbeat_test)
        self.create_service(Trigger, "auto_resume", self.auto_resume)
        self.create_service(Trigger, "enable_auto_stand", self.enable_auto_stand)
        self.create_service(Trigger, "disable_auto_stand", self.disable_auto_stand)
        self.create_service(Trigger, "select_assist_mode", self.select_assist_mode)
        self.create_service(Trigger, "select_normal_mode", self.select_normal_mode)
        self.create_service(Trigger, "select_stairs_mode", self.select_stairs_mode)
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
        if self.settings.native:
            return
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
        if self.straight.active:
            response.success, response.message = False, "test_already_active"
            return response
        state = self.session.state()
        now = time.monotonic()
        blockers = self.arm_blockers(state, now)
        if blockers:
            self.gate.disarm(blockers[0])
            response.success, response.message = False, blockers[0]
            return response
        response.success = self.gate.arm(now, now + self.settings.arm_seconds,
            state, self.proposal, self.safety_ok(state, now))
        response.message = self.gate.reason
        return response

    def disarm(self, request, response):
        # A browser may send its stop after learning that a guard already
        # stopped the test. Keep that first cause visible in status and logs.
        try:
            self.auto.inhibit("operator_disarmed")
        except OSError as exc:
            self.get_logger().error("Cannot persist automatic stop: " + str(exc))
        if self.straight.active:
            self.straight.stop()
        self.session.stop_test(time.monotonic())
        self.test_log.stop("operator_disarmed")
        self.gate.disarm("operator_disarmed")
        self.session.cancel_assist()
        self.session.set_velocity(0, 0, time.monotonic(), self.session.state().fault_epoch)
        response.success, response.message = True, self.gate.reason
        return response

    def auto_resume(self, request, response):
        if not self.auto.enabled or not self.auto.exclusive:
            response.success, response.message = False, "auto_permission_disabled"
        elif self.straight.active or self.gate.armed:
            response.success, response.message = False, "disarm_first"
        else:
            try:
                self.auto.resume()
                self.auto_owned_mode = False
                response.success, response.message = True, "auto_waiting_tag"
            except OSError:
                response.success, response.message = False, "auto_state_unwritable"
        return response

    def enable_auto_stand(self, request, response):
        return self.set_auto_stand(True, response)

    def disable_auto_stand(self, request, response):
        return self.set_auto_stand(False, response)

    def set_auto_stand(self, enabled, response):
        try:
            self.auto.set_auto_stand(enabled)
        except OSError:
            response.success, response.message = False, "auto_stand_save_failed"
            return response
        if not enabled and self.session.cancel_queued_stand():
            self.auto.stand_started = None
        # A sent posture cannot be recalled. Keep its feedback gate until done;
        # this setting never resumes a stopped follower or commands a lie-down.
        response.success, response.message = True, (
            "auto_stand_enabled" if enabled else "auto_stand_disabled")
        return response

    def automatic_tick(self, now, state):
        if not self.test_allowed():
            self.auto.phase, self.auto.reason = "disabled", "test_disabled"
            return
        if self.auto.enabled and not self.auto.inhibited and state.connected and 0 <= now-state.basic_at <= .8:
            takeover = self.auto_owned_mode and (state.mode, state.gait) != (self.follow_mode.value, self.follow_mode.gait)
            if state.hes not in (None, 0):
                try:
                    self.auto.inhibit("emergency_stop")
                except OSError:
                    self.get_logger().error("Cannot persist emergency stop")
                self.straight.stop(self.auto.reason)
                self.session.stop_test(now)
                return
            if takeover:
                # The operator temporarily owns the chassis. Releasing the
                # controller must return to automatic acquisition without a
                # browser click or a persisted lock.
                self.straight.stop("manual_handover")
                self.session.stop_test(now)
                self.session.cancel_assist()
                self.auto_owned_mode = False
                self.auto.release_for_manual(now)
                return
        context = self.straight.direction_context or {}
        target_ok = self.straight.acquisition_ready(now, self.test_target_reason)
        prox = getattr(self.straight, "proximity_context", None)
        if self.straight.active and isinstance(prox, dict) and prox.get("near_now"):
            # Do not time out following while the person is standing right in front.
            target_ok = True
        elif self.straight.active and (self.straight.side_search.detail or self.straight.rear_turn.detail):
            target_ok = (context.get("pair_at") is not None
                         and 0 <= now-context["pair_at"] <= .3
                         and all(type(context.get(k)) in (int, float) and math.isfinite(context[k]) and .5 < context[k]
                                 for k in ("A_distance_m", "B_distance_m")))
        blocker = state.assist_blocker(now, self.auto.exclusive, require_stationary=True,
                                      follow_mode=self.follow_mode.value, follow_gait=self.follow_mode.gait)
        try:
            stand = self.auto.stand_input
            if self.auto.stand_step(now, state, self.session, target_ok=stand["ready"],
                                    pair_at=stand["pair_at"], active=self.straight.active,
                                    target_reason=stand["reason"]):
                return
            action = self.auto.step(now, target_ok=target_ok, pair_at=context.get("pair_at"),
                active=self.straight.active, robot_ready=state.ready(now, native=True, follow_mode=self.follow_mode.value, follow_gait=self.follow_mode.gait)
                    and 0 <= now-state.motion_at <= .3 and blocker is None,
                prepare_blocker=blocker, mode=state.mode, assist_status=self.session.assist_status())
            if action == "prepare":
                self.session.confirm_test_control(now)
                ok, reason = self.session.request_assist(now, require_stationary=True)
                if not ok:
                    self.auto.reason = reason
            elif action == "start":
                response = self.start_follow(None, SimpleNamespace(success=False, message=""))
                if not response.success:
                    self.auto.inhibit(response.message)
                else:
                    self.auto_owned_mode = True
            elif action == "stop_wait":
                self.straight.stop("auto_target_lost")
                self.session.stop_test(now)
                self.test_log.stop("auto_target_lost")
                self.session.cancel_assist()
                self.auto_owned_mode = False
        except OSError as exc:
            self.auto.inhibited, self.auto.reason = True, "auto_state_unwritable"
            self.straight.stop("auto_state_unwritable")
            self.session.stop_test(now)
            self.get_logger().error(str(exc))

    def select_assist_mode(self, request, response):
        return self.select_follow_mode("assist", response)

    def select_normal_mode(self, request, response):
        return self.select_follow_mode("normal", response)

    def select_stairs_mode(self, request, response):
        return self.select_follow_mode("normal_stairs", response)

    def select_follow_mode(self, name, response):
        if not self.test_allowed():
            response.success, response.message = False, "test_disabled"
            return response
        if self.follow_mode.name == name:
            response.success, response.message = True, "follow_mode_saved"
            return response
        now = time.monotonic()
        # Revoke motion before writing selection; this service never sends a mode
        # request while moving. Automatic acquisition still requires stationarity.
        self.straight.stop("follow_mode_changing")
        self.session.stop_test(now)
        self.session.cancel_assist()
        self.test_log.stop("follow_mode_changing")
        self.auto_owned_mode = False
        try:
            self.follow_mode.save(name)
        except OSError:
            self.auto.inhibited = True
            self.auto.reason, self.auto.phase = "follow_mode_save_failed", "inhibited"
            response.success, response.message = False, "follow_mode_save_failed"
            return response
        self.session.select_follow_mode(self.follow_mode.value, now, follow_gait=self.follow_mode.gait)
        self.straight.follow_mode = self.auto.follow_mode = self.follow_mode.value
        self.straight.follow_gait = self.follow_mode.gait
        # Selecting a mode must not undo an emergency or an explicit Stop.
        if not self.auto.inhibited:
            self.auto.release_for_manual(now)
            self.auto.reason = "follow_mode_saved"
        response.success, response.message = True, "follow_mode_saved"
        return response

    def enable_native(self, request, response):
        if self.follow_mode.value != 2:
            response.success, response.message = False, "normal_mode_no_avoidance"
        elif self.gate.armed or self.straight.active:
            response.success, response.message = False, "disarm_first"
        else:
            response.success, response.message = self.session.request_assist(time.monotonic())
        return response

    def test_allowed(self):
        # Never mix raw commissioning fractions with calibrated SI execution.
        return (self.settings.straight_test_enabled and self.settings.native
                and not self.settings.enabled and not self.gate.armed)

    def prepare_test(self, request, response):
        if not self.test_allowed() or self.straight.active:
            response.success, response.message = False, "test_disabled"
        else:
            now = time.monotonic()
            self.session.confirm_test_control(now)
            self.straight.confirm(now)
            response.success, response.message = True, "test_prepared"
        return response

    def start_follow(self, request, response):
        """Atomic API preparation/start on the single-threaded ROS executor."""
        if self.straight.active:
            response.success, response.message = True, "already_running"
            return response
        self.prepare_test(request, response)
        if not response.success:
            return response
        return self.start_test(request, response)

    def start_test(self, request, response):
        state = self.session.state()
        now = time.monotonic()
        blockers = self.test_blockers(state, now)
        response.success, response.message = self.straight.start(now, state, blockers)
        if response.success and not self.session.start_test_control(now, self.straight.until):
            self.straight.stop("test_confirmation_required")
            response.success, response.message = False, "test_confirmation_required"
        if response.success and not self.test_log.begin({
                "controller": "B_front_forward_and_turn", "anchor_id": self.straight.anchor_id,
                "tag_id": self.straight.tag_id, "bearing_convention": "left_positive_right_negative",
                "duration_s": self.straight.duration, "max_x": self.straight.max_fraction,
                "max_yaw": self.straight.max_yaw_fraction, "complete_calibration": False,
                "yaw_policy": "approach_continuous_segments", "forward_turn_deadband_deg": FORWARD_TURN_DEADBAND_DEG, "target_loss_policy": "zero_and_wait",
                "max_bearing_deg": TEST_MAX_BEARING_DEG, "acquisition_policy": "stable_direction_then_align", "measured_angular_speed_limit_rps": None,
                "measured_speed_limits": None, "stationary_required": False,
                "rear_fast_fraction": REAR_FAST_FRACTION, "rear_slow_fraction": REAR_SLOW_FRACTION, "rear_slow_at_deg": REAR_SLOW_AT_DEG, "side_search_policy": "last_direction_45deg_to_180deg_12s", "rear_alignment_policy": "median5_hold5_release10", "rear_policy": "heading_177_then_front_align", "front_rear_policy": "dual_range_required", "front_rear_margin_m": FRONT_REAR_MARGIN_M,
                "distance_policy": "stop_at_0_5m", "hold_distance_m": self.straight.stop_distance_m, "forward_policy": "tag_speed_and_distance_catchup_45_to_90pct", "follow_distance_m": FOLLOW_DISTANCE_M, "catchup_enter_m": CATCHUP_ENTER_M, "min_moving_axis_fraction": MIN_MOVING_FORWARD_FRACTION, "browser_required": False, "run_policy": "local_until_stop",
                "turn_strategy": {"min_angle_rad": MIN_ANGLE_RAD, "max_angle_rad": MAX_ANGLE_RAD,
                                  "angle_gain": ANGLE_GAIN, "timing_max_rad_s": MAX_RAD_S,
                                  "wait_after_command_s": WAIT_AFTER_COMMAND_S, "stationary_s": None},
                "reference": {"distance_offset_m": next(a for a in self.config.anchors if a.name == "B").distance_offset_m,
                              "azimuth_offset_deg": next(a for a in self.config.anchors if a.name == "B").azimuth_offset_deg}}):
            self.straight.stop("test_log_unavailable")
            response.success, response.message = False, "test_log_unavailable"
        return response

    def test_blockers(self, state, now):
        blockers = self.straight.blockers(now, state, self.test_target_reason, self.test_allowed())
        if self.session.test_fault and "test_confirmation_required" not in blockers:
            blockers.append("test_confirmation_required")
        return blockers

    def heartbeat_test(self, request, response):
        response.success = self.straight.heartbeat(time.monotonic())
        response.message = "test_heartbeat" if response.success else self.straight.reason
        return response

    def safety_ok(self, state, now):
        if self.settings.native:
            return (self.settings.native_avoidance_verified and self.settings.axis_ready
                    and state.ready(now, native=True))
        return self.monitor_ok(now)

    def arm_blockers(self, state, now):
        blockers = []
        for ok, reason in ((self.settings.enabled, "execution_disabled"),
                           (self.settings.exclusive, "exclusive_control_unconfirmed"),
                           (self.settings.stop_verified, "stop_unverified"),
                           (self.config.calibration_ok, "uncalibrated")):
            if not ok:
                blockers.append(reason)
        if self.settings.native:
            if self.follow_mode.value == 0:
                blockers.append("normal_mode_raw_follow_only")
            if not self.settings.axis_ready:
                blockers.append("axis_scale_unconfirmed")
            if not self.settings.native_avoidance_verified:
                blockers.append("native_avoidance_unverified")
            if state.mode != 2:
                blockers.append("native_mode_required")
            if state.ooa not in (1, 2, 3) or not 0 <= now-state.basic_at <= .8:
                blockers.append("native_avoidance_not_ready")
        if not state.ready(now, native=self.settings.native):
            blockers.append("robot_not_ready")
        if not self.gate._valid_proposal(self.proposal, now):
            blockers.append("target_unavailable")
        if not self.settings.native and not self.monitor_ok(now):
            blockers.append("collision_monitor_not_ready")
        if self.session.assist_status() in ("queued", "awaiting_feedback"):
            blockers.append("command_pending")
        return blockers

    def tick(self):
        snapshot = self.runtime.tick()
        now = snapshot.now
        telemetry = self.runtime.payload(snapshot)
        self.auto.stand_input = stand_target(telemetry["anchors"], now,
            {a.name: a.anchor_id for a in self.config.anchors}, self.config.target.tag_id)
        target_anchors = self.range_filter.apply(now, telemetry["anchors"])
        self.test_target_reason, self.test_distance = self.straight.target(target_anchors.get("B"), now)
        b_target_reason = self.test_target_reason
        direction_reason = self.front_rear.update(target_anchors.get("B"), target_anchors.get("A"), now)
        self.test_target_reason = direction_reason or self.test_target_reason
        rear = target_anchors.get("A") or {}
        front_context = target_anchors.get("B") or {}
        if self.front_rear.paired_inputs:
            front_context, rear = self.front_rear.paired_inputs
        adjusted = rear.get("reference_adjusted") or {}
        front_adjusted = front_context.get("reference_adjusted") or {}
        ages = [rear.get("data_age_ms"), front_context.get("data_age_ms")]
        self.straight.direction_context = {**self.front_rear.detail,
            "A_azimuth_deg": adjusted.get("azimuth_deg"),
            "A_elevation_deg": adjusted.get("elevation_deg"),
            "B_azimuth_deg": front_adjusted.get("azimuth_deg"),
            "B_elevation_deg": front_adjusted.get("elevation_deg"),
            "pair_at": snapshot.now-max(ages)/1000 if all(type(v) in (int, float) for v in ages) else None}
        state_for_tracking = self.session.state()
        self.test_target_reason, self.straight.direction_context = self.continuity.apply(
            snapshot.now, self.straight.active and self.straight.rear_turn.detail is None
                and self.straight.side_search.detail is None,
            b_target_reason, direction_reason, self.straight.direction_context,
            self.straight.bearing_deg, self.test_distance, state_for_tracking.yaw, target_anchors)
        self.proposal = Proposal(snapshot.planned.vx, snapshot.planned.wz, now,
            snapshot.target.updated_at if snapshot.target.updated_at is not None else -math.inf,
            snapshot.target.valid, self.config.calibration_ok)
        msg = Twist()
        msg.linear.x, msg.angular.z = self.proposal.vx, self.proposal.wz
        self.raw_pub.publish(msg)
        state = self.session.state()
        # Telemetry may advance while the UWB snapshot is being computed.
        # Sample time AFTER the immutable state to avoid false future stamps.
        now = time.monotonic()
        # Native handler owns obstacle correction; do not substitute fake lidar
        # or pretend the legacy filtered topic is the handler's actual output.
        safe = (self.proposal.vx, self.proposal.wz, now) if self.settings.native else self.safe
        vx, wz = self.gate.decide(now, state, self.proposal, safe, self.safety_ok(state, now))
        self.session.set_velocity(vx, wz, now, state.fault_epoch)
        was_active = self.straight.active
        self.straight.proximity_context = self.proximity.update(snapshot.now, telemetry["anchors"])
        fraction = self.straight.step(now, state, self.test_target_reason, self.test_distance,
                                     self.test_allowed(), self.session.test_fault)
        if was_active and not self.straight.active:
            try:
                manual_handover = (self.auto_owned_mode and state.mode in (0, 2)
                    and (state.mode, state.gait) != (self.follow_mode.value, self.follow_mode.gait) and state.connected and not state.error
                    and state.hes == 0 and state.motion == 17 and (state.mode, state.gait) in ((0, 0x1001), (0, 0x1003), (2, 0x1001))
                    and state.charge == 0 and state.sleep == 0
                    and 0 <= now-state.basic_at <= .8 and 0 <= now-state.motion_at <= .3)
                manual_lie_down = (self.auto_owned_mode and state.mode in (0, 2)
                    and state.motion in (0, 4) and state.gait in (0, 0x1001, 0x1003)
                    and state.connected and not state.error and state.hes == 0
                    and state.charge == 0 and state.sleep == 0
                    and 0 <= now-state.basic_at <= .8 and 0 <= now-state.motion_at <= .3)
                self.auto_owned_mode = False
                if manual_handover:
                    self.session.cancel_assist()
                    self.auto.release_for_manual(now)
                elif manual_lie_down:
                    self.session.cancel_assist()
                    self.auto.release_for_manual_lie_down(now)
                elif self.auto.enabled and self.auto.is_recoverable_fault(self.straight.reason):
                    self.auto.recover_after_fault(now, self.straight.reason)
                else:
                    self.auto.inhibit(self.straight.reason)
            except OSError:
                self.get_logger().error("Cannot persist automatic fault stop")
        self.automatic_tick(now, state)
        if self.straight.active:
            self.session.set_test_axis(fraction, now, self.straight.epoch,
                                       self.straight.until,
                                       yaw=self.straight.yaw_fraction)
        elif was_active:
            self.session.stop_test(now)
        if not self.test_log.sample({"active": self.straight.active, "reason": self.straight.reason,
                "target_reason": self.test_target_reason, "distance_m": self.test_distance,
                "tracking": self.continuity.detail,
                "proximity_guard": self.proximity.detail,
                "distance_brake": self.straight.brake_detail,
                "side_search": self.straight.side_search.detail,
                "side_search_eligibility": self.straight.side_search.eligibility,
                "forward_speed": self.straight.forward.detail,
                "last_side_search": self.straight.last_side_search,
                "rear_turn": self.straight.rear_turn.detail,
                "last_rear_turn": self.straight.last_rear_turn,
                "front_rear": self.front_rear.detail,
                "target_wait_reason": self.straight.target_wait_reason,
                "turn_segment": self.straight.turn.detail,
                "bearing_deg": self.straight.bearing_deg, "range_recovery": self.straight.range_detail, "A": target_anchors.get("A"), "B": target_anchors.get("B"),
                "requested_axes": {"x": fraction, "yaw": self.straight.yaw_fraction},
                "last_wire": self.session.last_wire,
                "robot": {"mode": state.mode, "motion": state.motion, "gait": state.gait,
                          "ooa": state.ooa, "hes": state.hes, "error": state.error,
                          "basic_age_s": now-state.basic_at if math.isfinite(state.basic_at) else None,
                          "motion_age_s": now-state.motion_at if math.isfinite(state.motion_at) else None,
                          "vx": state.vx, "vy": state.vy, "wz": state.wz,
                          "yaw_rad": state.yaw}}):
            self.straight.stop("test_log_unavailable")
            self.session.stop_test(now)
            try:
                self.auto.inhibit("test_log_unavailable")
            except OSError:
                self.get_logger().error("Cannot persist log failure stop")
            fraction = 0.0
        observed = (state.mode, state.motion, state.gait, state.hes, state.ooa, state.error)
        if observed != self.last_state:
            self.get_logger().info(json.dumps({"event": "robot_state_change", "previous": self.last_state,
                "current": observed, "fault_epoch": state.fault_epoch, "monotonic": now}))
            self.last_state = observed
        if now >= self.next_log:
            report = {"enabled": self.settings.enabled, "armed": self.gate.armed,
                "reason": self.gate.reason, "target_valid": snapshot.target.valid,
                "target_reason": snapshot.target.reason, "calibrated": self.config.calibration_ok,
                "mode": state.mode, "motion": state.motion, "gait": state.gait,
                "robot_ready": state.ready(now, native=self.settings.native, follow_mode=self.follow_mode.value, follow_gait=self.follow_mode.gait), "monitor_ok": self.monitor_ok(now),
                "monitor_active": self.monitor_active,
                "cloud_age_s": round(now-self.cloud_at, 3) if math.isfinite(self.cloud_at) else None,
                "filtered_age_s": round(now-self.safe[2], 3) if self.safe else None,
                "candidate": [msg.linear.x, msg.angular.z], "requested": [vx, wz],
                "last_sent": self.session.last_sent, "monotonic": now,
                "telemetry": telemetry,
                "auto_follow": {**self.auto.status(), "stand_request": self.session.stand_status()},
                "follow_mode": self.follow_mode.status(state.mode, state.gait),
                "tracking": self.continuity.detail,
                "test": {"available": self.test_allowed(), "active": self.straight.active,
                    "reason": self.straight.reason,
                    "blockers": self.test_blockers(state, now),
                    "confirmed": self.straight.active or now < self.straight.confirmed_until,
                    "confirm_remaining_s": None if self.straight.active else max(0, round(self.straight.confirmed_until-now, 1)),
                    "remaining_s": None if self.straight.active else 0,
                    "duration_s": self.straight.duration, "max_axis_fraction": self.straight.max_fraction,
                    "axis_fraction": fraction, "yaw_fraction": self.straight.yaw_fraction,
                    "max_yaw_fraction": self.straight.max_yaw_fraction,
                    "bearing_deg": self.straight.bearing_deg, "turn_first": self.straight.turn_first,
                    "align_before_forward": self.straight.align_before_forward,
                    "bearing_convention": "front_zero_left_positive_right_negative",
                    "turn_segment": self.straight.turn.detail,
                    "distance_m": self.test_distance, "target_reason": self.test_target_reason,
                    "range_recovery": self.straight.range_detail,
                    "range_filter": {k: (v or {}).get('range_filter') for k, v in target_anchors.items()},
                    "proximity_guard": self.proximity.detail,
                    "distance_brake": self.straight.brake_detail,
                    "side_search": self.straight.side_search.detail,
                    "side_search_eligibility": self.straight.side_search.eligibility,
                    "forward_speed": self.straight.forward.detail,
                    "last_side_search": self.straight.last_side_search,
                    "rear_turn": self.straight.rear_turn.detail,
                    "last_rear_turn": self.straight.last_rear_turn,
                    "front_rear": self.front_rear.detail,
                    "target_wait_reason": self.straight.target_wait_reason,
                    "target_wait_s": max(0, now-self.straight.target_wait_since) if self.straight.target_wait_since is not None else 0,
                    "yaw_policy": "approach_continuous_segments", "forward_turn_deadband_deg": FORWARD_TURN_DEADBAND_DEG, "target_loss_policy": "zero_and_wait",
                    "max_bearing_deg": TEST_MAX_BEARING_DEG, "acquisition_policy": "stable_direction_then_align", "measured_angular_speed_limit_rps": None,
                    "measured_speed_limits": None, "stationary_required": False,
                    "rear_fast_fraction": REAR_FAST_FRACTION, "rear_slow_fraction": REAR_SLOW_FRACTION, "rear_slow_at_deg": REAR_SLOW_AT_DEG, "side_search_policy": "last_direction_45deg_to_180deg_12s", "rear_alignment_policy": "median5_hold5_release10", "rear_policy": "heading_177_then_front_align", "front_rear_policy": "dual_range_required", "front_rear_margin_m": FRONT_REAR_MARGIN_M,
                    "distance_policy": "stop_at_0_5m", "hold_distance_m": self.straight.stop_distance_m, "forward_policy": "tag_speed_and_distance_catchup_45_to_90pct", "follow_distance_m": FOLLOW_DISTANCE_M, "catchup_enter_m": CATCHUP_ENTER_M, "min_moving_axis_fraction": MIN_MOVING_FORWARD_FRACTION, "browser_required": False, "run_policy": "local_until_stop",
                    "scope": "B_front_forward_and_turn", "complete_calibration": False},
                "avoidance_backend": self.settings.avoidance_backend,
                "safety_ready": self.safety_ok(state, now),
                "arm_blockers": self.arm_blockers(state, now),
                "native": {"ooa": state.ooa,
                    "status_fresh": 0 <= now-state.basic_at <= .8,
                    "ready": state.ready(now, native=True),
                    "verified": self.settings.native_avoidance_verified,
                    "axis_scale_confirmed": self.settings.axis_ready,
                    "mode_request": self.session.assist_status(),
                    "enable_blocker": ("native_backend_required" if not self.settings.native else
                        "disarm_first" if self.gate.armed or self.straight.active else
                        "command_pending" if self.session.assist_status() in ("queued", "awaiting_feedback") else
                        state.assist_blocker(now, self.settings.exclusive or self.session.test_confirmed(now),
                                            require_stationary=not self.session.test_confirmed(now)))},
                "last_wire": self.session.last_wire,
                "measured": {"vx": state.vx, "vy": state.vy, "wz": state.wz,
                             "yaw_rad": state.yaw}}
            report["test"].update(log_name=self.test_log.name, log_error=self.test_log.error)
            self.status_pub.publish(String(data=json.dumps(report, allow_nan=False)))
            self.get_logger().info(json.dumps(report))
            self.next_log = now + 1

    def close(self):
        self.straight.stop("shutdown")
        self.session.stop_test(time.monotonic())
        self.test_log.close()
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
