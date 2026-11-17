import json
import math
import socket
import tempfile
import threading
import time
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

from m20_follow.calibrate import build_table
from m20_follow.gate import ExecutionGate, Proposal
from m20_follow.settings import load_settings
from m20_follow.transport import (Decoder, M20Session, RobotState, VELOCITY, encode, update_state)


def ready(now=100):
    return RobotState(True, 1, 17, 0x3002, 0, now, now, 0.0, 0.0, 5, "")


class ProtocolTest(unittest.TestCase):
    def test_stream_fragmentation_resync_and_fields(self):
        frame = encode(*VELOCITY, {"X": .2, "Yaw": -.1}, 65537)
        self.assertEqual(frame[:4], bytes.fromhex("eb91eb90"))
        self.assertEqual(frame[6:8], b"\x01\x00")
        self.assertEqual(int.from_bytes(frame[4:6], "little"), len(frame)-16)
        d = Decoder()
        self.assertEqual(d.feed(b"noise"+frame[:10]), [])
        messages = d.feed(frame[10:]+frame)
        self.assertEqual(len(messages), 2)
        self.assertEqual(messages[0]["Items"], {"X": .2, "Yaw": -.1})

    def test_transient_mode_loss_is_latched(self):
        s = ready()
        msg = {"Type": 0x100064, "Command": 0xf00000,
               "Items": {"BasicStatus": {"ControlUsageMode": 0, "Gait": 0x3002, "HES": 0}}}
        lost = update_state(s, msg, 100.01)
        msg["Items"]["BasicStatus"]["ControlUsageMode"] = 1
        restored = update_state(lost, msg, 100.02)
        self.assertTrue(restored.ready(100.02))
        self.assertNotEqual(restored.fault_epoch, s.fault_epoch)

    def test_stale_and_unknown_telemetry_deny_motion(self):
        for state in (RobotState(), replace(ready(), basic_at=98),
                      replace(ready(), motion_at=98), replace(ready(), hes=1)):
            self.assertFalse(state.ready(100))


class GateTest(unittest.TestCase):
    def setUp(self):
        self.state = ready()
        self.p = Proposal(.25, -.25, 100, 100, True, True)
        self.safe = (.25, -.25, 100)
        self.gate = ExecutionGate(enabled=True, exclusive=True, stop_verified=True)

    def arm(self):
        self.assertTrue(self.gate.arm(100, 130, self.state, self.p, True))

    def test_defaults_and_preflight_are_closed(self):
        self.assertFalse(ExecutionGate().arm(100, 130, self.state, self.p, True))
        for p in (replace(self.p, calibrated=False), replace(self.p, valid=False),
                  replace(self.p, vx=math.nan), replace(self.p, received_at=99)):
            self.assertFalse(self.gate.arm(100, 130, self.state, p, True))
        self.assertFalse(self.gate.arm(100, 161, self.state, self.p, True))

    def test_starts_slow_filter_only_attenuates_and_stop_is_immediate(self):
        self.arm()
        vx, wz = self.gate.decide(100, self.state, self.p, (9, -9, 100), True)
        self.assertLessEqual(vx, .01 + 1e-9)
        self.assertLessEqual(abs(wz), .015 + 1e-9)
        self.assertEqual(self.gate.decide(100.05, self.state, self.p, (0, 0, 100), True), (0, 0))
        self.assertEqual(self.gate.decide(100.1, self.state, self.p, (-.3, .3, 100), True), (0, 0))

    def test_faults_latch_disarm(self):
        for name, state, safe, monitor, now in (
            ("mode", replace(self.state, mode=0), self.safe, True, 100),
            ("transient", replace(self.state, fault_epoch=6), self.safe, True, 100),
            ("robot_age", replace(self.state, motion_at=98), self.safe, True, 100),
            ("filter_age", self.state, (.2, .2, 99), True, 100),
            ("sensor", self.state, self.safe, False, 100),
            ("NaN", self.state, (math.nan, 0, 100), True, 100),
            ("lease", self.state, self.safe, True, 130)):
            with self.subTest(name=name):
                self.arm()
                self.assertEqual(self.gate.decide(now, state, self.p, safe, monitor), (0, 0))
                self.assertFalse(self.gate.armed)

    def test_target_loss_stops_and_waits(self):
        self.arm()
        self.gate.decide(100, self.state, self.p, self.safe, True)
        self.assertEqual(self.gate.decide(100.05, self.state, replace(self.p, valid=False), self.safe, True), (0, 0))
        self.assertTrue(self.gate.armed)


class TransportTest(unittest.TestCase):
    def test_watchdog_and_epoch_check_each_send(self):
        session = M20Session("unused", 1, enabled=True)
        session._state = ready()
        session.set_velocity(.2, .1, 100, 5)
        self.assertEqual(session.permitted_velocity(100.1), (.2, .1))
        self.assertEqual(session.permitted_velocity(100.21), (0, 0))
        session._state = replace(ready(), fault_epoch=6)
        self.assertEqual(session.permitted_velocity(100.1), (0, 0))

    def test_worker_samples_time_after_the_shared_snapshot(self):
        session = M20Session("unused", 1, enabled=True)
        session._state = ready(100.1)
        session.set_velocity(.2, .1, 100.1, 5)
        with patch("m20_follow.transport.time.monotonic", return_value=100.11):
            self.assertEqual(session.permitted_velocity(), (.2, .1))

    def test_observation_never_sends_velocity_even_on_shutdown(self):
        # Real socket pair tests the worker, not just a mocked send method.
        client, server = socket.socketpair()
        server.settimeout(.1)
        session = M20Session("unused", 1, enabled=False)
        with patch("m20_follow.transport.socket.create_connection", return_value=client):
            session.start()
            data = server.recv(65536)
            session.close()
        while True:
            try:
                chunk = server.recv(65536)
            except socket.timeout:
                break
            if not chunk:
                break
            data += chunk
        server.close()
        messages = Decoder().feed(data)
        self.assertTrue(messages)
        self.assertTrue(all((m["Type"], m["Command"]) != VELOCITY for m in messages))


class CalibrationTest(unittest.TestCase):
    def rows(self, reverse=False):
        return [{"true_deg": a, "raw_deg": (-a if reverse else a)+noise}
                for a in (-60, -40, -20, 0, 20, 40, 60) for noise in (-1, 0, 0, 1)*5]

    def test_seven_pose_candidate_does_not_certify_mount(self):
        result = build_table(self.rows())
        self.assertEqual(len(result["azimuth_calibration"]), 7)
        self.assertFalse(result["calibrated"])
        with self.assertRaises(ValueError):
            build_table(self.rows(True))
        self.assertEqual(len(build_table(self.rows(True), invert=True)["azimuth_calibration"]), 7)

    def test_missing_samples_and_unstable_measurements_rejected(self):
        with self.assertRaises(ValueError):
            build_table(self.rows()[:20])
        rows = [{"true_deg": a, "raw_deg": a+n}
                for a in (-60, -40, -20, 0, 20, 40, 60) for n in (-10, 10)*10]
        with self.assertRaises(ValueError):
            build_table(rows)

    def test_settings_use_registry_and_reject_string_booleans(self):
        root = Path(__file__).resolve().parents[1]
        settings = load_settings(root/"execution.json", root.parents[1]/"项目/config/default_ports.json")
        self.assertFalse(settings.enabled)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"execution.json"
            raw = json.loads((root/"execution.json").read_text())
            raw["enabled"] = "false"
            path.write_text(json.dumps(raw))
            with self.assertRaises(ValueError):
                load_settings(path, root.parents[1]/"项目/config/default_ports.json")
