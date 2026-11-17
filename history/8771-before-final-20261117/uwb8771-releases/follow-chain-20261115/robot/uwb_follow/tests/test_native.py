"""Native assist contract: mode, normalized units and per-send feedback gates."""
import json
import math
import socket
import tempfile
import time
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

from m20_follow.gate import ExecutionGate, Proposal
from m20_follow.settings import Settings, load_settings
from m20_follow.transport import AXIS, MODE, VELOCITY, Decoder, M20Session, RobotState, update_state


def settings(**changes):
    return replace(Settings("unused", 1, True, True, True, False, 30,
        "native_assist", True, 2.0, 4.0, .1, True), **changes)


def ready(now=100):
    return RobotState(connected=True, mode=2, motion=17, gait=0x1001, hes=0,
        basic_at=now, motion_at=now, vx=0., vy=0., wz=0., error="", fault_epoch=5,
        ooa=2, charge=0, sleep=0, stationary_since=now-1)


def basic(mode=2, ooa=2):
    return {"Type": 0x100064, "Command": 0xf00000,
            "Items": {"BasicStatus": {"ControlUsageMode": mode, "Gait": 0x1001,
                "HES": 0, "OOA": ooa, "Charge": 0, "Sleep": 0}}}


class NativeTest(unittest.TestCase):
    def test_heading_feedback_preserves_raw_sign_and_invalidates_missing(self):
        message = {"Type": 0x100001, "Command": 0xf00000,
            "Items": {"MotionStatus": {"MotionState": 17, "LinearX": 0.,
                "LinearY": 0., "AngularZ": -.1, "Yaw": -1.2}}}
        state = update_state(ready(), message, 100.1, native=True)
        self.assertEqual(state.yaw, -1.2)
        for value in (None, math.nan, True, "1.2"):
            message["Items"]["MotionStatus"]["Yaw"] = value
            self.assertIsNone(update_state(state, message, 100.2, native=True).yaw)

    def test_native_readiness_does_not_accept_navigation_or_unknown_ooa(self):
        for ooa in (1, 2, 3):
            self.assertTrue(replace(ready(), ooa=ooa).ready(100, native=True))
        for state in (replace(ready(), mode=1), replace(ready(), gait=0x3002),
                      replace(ready(), ooa=0), replace(ready(), ooa=None),
                      replace(ready(), ooa=9), replace(ready(), charge=2),
                      replace(ready(), sleep=1), replace(ready(), basic_at=98)):
            self.assertFalse(state.ready(100, native=True))

    def test_ooa_loss_between_ros_ticks_latches_epoch(self):
        state = ready()
        lost = update_state(state, basic(ooa=0), 100.01, native=True)
        restored = update_state(lost, basic(), 100.02, native=True)
        self.assertTrue(restored.ready(100.02, native=True))
        self.assertGreater(restored.fault_epoch, state.fault_epoch)
        # Missing OOA must clear its previous value, never retain a ready cache.
        msg = basic(); del msg["Items"]["BasicStatus"]["OOA"]
        self.assertIsNone(update_state(state, msg, 100.01, native=True).ooa)

    def test_normalization_and_fraction_limit(self):
        session = M20Session("unused", 1, settings=settings())
        self.assertEqual(session.wire_command(.1, -.2), (AXIS, .05, -.05))
        self.assertEqual(session.wire_command(.25, -.25), (AXIS, .1, -.0625))
        session.settings = settings(axis_scale_confirmed=False)
        self.assertEqual(session.wire_command(.25, .25), (AXIS, 0, 0))

    def test_sender_rechecks_native_feedback_scales_and_watchdog(self):
        session = M20Session("unused", 1, settings=settings(), enabled=True)
        session._state = ready()
        session.set_velocity(.2, -.1, 100, 5)
        self.assertEqual(session.permitted_velocity(100.1), (.2, -.1))
        for state in (replace(ready(), ooa=0), replace(ready(), mode=0),
                      replace(ready(), fault_epoch=6), replace(ready(), motion_at=98)):
            session._state = state
            self.assertEqual(session.permitted_velocity(100.1), (0, 0))
        session._state = ready()
        self.assertEqual(session.permitted_velocity(100.21), (0, 0))
        for config in (settings(axis_scale_confirmed=False), settings(exclusive=False),
                       settings(native_avoidance_verified=False), settings(stop_verified=False)):
            session.settings = config
            self.assertEqual(session.permitted_velocity(100.1), (0, 0))

    def test_gate_ooa_failure_requires_new_arm(self):
        gate = ExecutionGate(enabled=True, exclusive=True, stop_verified=True, native=True)
        p = Proposal(.2, .1, 100, 100, True, True)
        self.assertTrue(gate.arm(100, 130, ready(), p, True))
        self.assertGreater(gate.decide(100, ready(), p, (.2, .1, 100), True)[0], 0)
        self.assertEqual(gate.decide(100.1, replace(ready(), ooa=0), p, (.2, .1, 100), False), (0, 0))
        self.assertFalse(gate.armed)
        self.assertEqual(gate.decide(100.2, ready(), p, (.2, .1, 100), True), (0, 0))

    def test_stationarity_requires_continuous_xyz_yaw_observations(self):
        msg = {"Type": 0x100001, "Command": 0xf00000,
               "Items": {"MotionStatus": {"MotionState": 17, "LinearX": 0., "LinearY": 0., "AngularZ": 0.}}}
        state = replace(ready(), stationary_since=None)
        for stamp in (100., 100.2, 100.4, 100.61):
            state = update_state(state, msg, stamp, native=True)
        self.assertIsNone(state.assist_blocker(100.61, True))
        msg["Items"]["MotionStatus"]["LinearY"] = .1
        state = update_state(state, msg, 100.7, native=True)
        self.assertEqual(state.assist_blocker(100.7, True), "robot_not_stationary")
        del msg["Items"]["MotionStatus"]["LinearY"]
        self.assertIsNone(update_state(state, msg, 100.8, native=True).stationary_since)

    def test_mode_request_rejects_takeover_and_stale_state(self):
        session = M20Session("unused", 1, settings=settings())
        for state in (replace(ready(), mode=1), replace(ready(), gait=0x3002),
                      replace(ready(), stationary_since=None), replace(ready(), motion_at=99),
                      replace(ready(), hes=1), replace(ready(), charge=2), replace(ready(), ooa=None)):
            session._state = state
            self.assertFalse(session.request_assist(100)[0])
        session._state = ready(); session.settings = settings(exclusive=False)
        self.assertEqual(session.request_assist(100), (False, "exclusive_control_unconfirmed"))

    def test_explicit_mode_request_is_one_shot_and_needs_feedback(self):
        session = M20Session("unused", 1, settings=settings())
        session._state = replace(ready(), mode=0, ooa=0)
        self.assertTrue(session.request_assist(100)[0])
        client, server = socket.socketpair()
        try:
            session._mode_tick(client, 100.1)
            messages = Decoder().feed(server.recv(65536))
            self.assertEqual([(m["Type"], m["Command"], m["Items"]) for m in messages], [(*MODE, {"Mode": 2})])
            self.assertEqual(session.assist_status(), "awaiting_feedback")
            session._mode_tick(client, 103)
            self.assertEqual(session.assist_status(), "native_mode_feedback_timeout")
            with patch.object(session, "_send") as send:
                session._mode_tick(client, 104)
                send.assert_not_called()
        finally:
            client.close(); server.close()

    def test_normal_mode_release_is_explicit_and_one_shot(self):
        session = M20Session("unused", 1, settings=settings())
        session._state = ready()
        self.assertEqual(session.request_normal(100), (True, "normal_mode_requested"))
        client, server = socket.socketpair()
        try:
            session._mode_tick(client, 100.1)
            messages = Decoder().feed(server.recv(65536))
            self.assertEqual([(m["Type"], m["Command"], m["Items"]) for m in messages],
                             [(*MODE, {"Mode": 0})])
            with patch.object(session, "_send") as send:
                session._mode_tick(client, 101)
                send.assert_not_called()
        finally:
            client.close(); server.close()

    def test_queued_request_rechecked_and_can_be_cancelled(self):
        session = M20Session("unused", 1, settings=settings())
        session._state = replace(ready(), mode=0, ooa=0)
        self.assertTrue(session.request_assist(100)[0])
        session._state = replace(session._state, vx=.2, stationary_since=None)
        with patch.object(session, "_send") as send:
            session._mode_tick(None, 100.1)
            send.assert_not_called()
        session._state = replace(ready(), mode=0, ooa=0)
        self.assertTrue(session.request_assist(100)[0]); session.cancel_assist()
        self.assertEqual(session.assist_status(), "cancelled")
        with patch.object(session, "_send") as send:
            session._mode_tick(None, 100.1); send.assert_not_called()

    def test_confirmed_commissioning_mode_request_has_no_stationary_gate(self):
        session = M20Session("unused", 1, settings=settings(straight_test_enabled=True))
        session.confirm_test_control(100)
        session._state = replace(ready(), mode=0, ooa=0, vx=.8, vy=.2, wz=.4, stationary_since=None)
        self.assertTrue(session.request_assist(100)[0])
        with patch.object(session, "_send") as send:
            session._mode_tick(None, 100.1)
            send.assert_called_once_with(None, MODE, {"Mode": 2})
        session._state = replace(session._state, vx=None)
        self.assertEqual(session.request_assist(100.1), (False, "test_velocity_invalid"))

    def test_native_observer_does_not_send_axes_or_modes_on_start_exit(self):
        client, server = socket.socketpair(); server.settimeout(.1)
        session = M20Session("unused", 1, settings=settings(), enabled=False)
        with patch("m20_follow.transport.socket.create_connection", return_value=client):
            session.start(); data = server.recv(65536); session.close()
        while True:
            try: chunk = server.recv(65536)
            except socket.timeout: break
            if not chunk: break
            data += chunk
        server.close()
        messages = Decoder().feed(data)
        self.assertTrue(messages)
        self.assertFalse(any((m["Type"], m["Command"]) in (AXIS, MODE, VELOCITY) for m in messages))

    def test_settings_reject_unknown_units_and_unconfirmed_values(self):
        root = Path(__file__).resolve().parents[1]
        raw = json.loads((root/"execution.json").read_text())
        ports = root.parents[1]/"项目/config/default_ports.json"
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)/"execution.json"
            for change in ({"avoidance_backend": "automatic"}, {"max_axis_fraction": .2},
                           {"linear_full_scale_mps": math.nan}, {"axis_scale_confirmed": True},
                           {"native_avoidance_verified": "true"}):
                path.write_text(json.dumps({**raw, **change}))
                with self.assertRaises(ValueError): load_settings(path, ports)
            config = load_settings(root/"execution.json", ports)
            self.assertTrue(config.native)
            self.assertFalse(config.enabled)
            self.assertFalse(config.axis_ready)
