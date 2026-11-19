"""M20S APDU/ASDU session with continuous telemetry and a velocity watchdog.

Protocol: docs/m20s_official/软件开发指南.pdf, sections 1.1, 1.2.1,
1.2.2, 1.2.4, 1.2.6 and 1.3. No periodic mode takeover is performed.
"""
from __future__ import annotations

import json
import math
import select
import socket
import threading
import time
from dataclasses import dataclass, replace
from datetime import datetime

from .adaptive_forward import MAX_FORWARD_FRACTION
from .follow_mode import valid_profile
from .straight_test import TEST_MAX_YAW_FRACTION, robot_blocker, velocity_feedback_valid

SYNC = bytes.fromhex("eb91eb90")
HEARTBEAT = (0x00100064, 0x00000005)
MOTION_QUERY = (0x00100001, 0x00F00000)
VELOCITY = (0x00100001, 0x00110002)
AXIS = (0x00100001, 0x00100002)
MODE = (0x00100002, 0x00500002)
GAIT = (0x00100001, 0x00300002)
POSTURE = (0x00100001, 0x00200002)


def encode(kind: int, command: int, items: dict, sequence: int = 0) -> bytes:
    body = json.dumps({"PatrolDevice": {"Type": kind, "Command": command,
        "Time": datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3], "Items": items}},
        separators=(",", ":"), allow_nan=False).encode()
    if len(body) > 65535:
        raise ValueError("ASDU too large")
    header = bytearray(16)
    header[:4] = SYNC
    header[4:6] = len(body).to_bytes(2, "little")
    header[6:8] = (sequence % 65536).to_bytes(2, "little")
    header[8:11] = bytes((1, 0, 1))
    return bytes(header) + body


class Decoder:
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, chunk: bytes) -> list[dict]:
        self.buffer.extend(chunk)
        result = []
        while len(self.buffer) >= 16:
            at = self.buffer.find(SYNC)
            if at < 0:
                self.buffer = self.buffer[-3:]
                break
            if at:
                del self.buffer[:at]
            if len(self.buffer) < 16:
                break
            size = int.from_bytes(self.buffer[4:6], "little")
            if not size or self.buffer[8:11] != bytes((1, 0, 1)):
                del self.buffer[:4]
                continue
            if len(self.buffer) < size + 16:
                break
            raw = bytes(self.buffer[16:16 + size])
            del self.buffer[:16 + size]
            try:
                value = json.loads(raw)
                if isinstance(value, dict) and isinstance(value.get("PatrolDevice"), dict):
                    result.append(value["PatrolDevice"])
            except (ValueError, UnicodeError):
                continue
        return result


@dataclass(frozen=True)
class RobotState:
    connected: bool = False
    mode: int | None = None
    motion: int | None = None
    gait: int | None = None
    hes: int | None = None
    basic_at: float = -math.inf
    motion_at: float = -math.inf
    vx: float | None = None
    wz: float | None = None
    fault_epoch: int = 0
    error: str = "not_connected"
    ooa: int | None = None
    vy: float | None = None
    charge: int | None = None
    sleep: int | None = None
    stationary_since: float | None = None
    yaw: float | None = None

    def ready(self, now: float, freshness: float = 0.8, *, native=False, follow_mode=2, follow_gait=0x1001) -> bool:
        return ((not native or valid_profile(follow_mode, follow_gait)) and self.connected and not self.error and self.mode == (follow_mode if native else 1) and self.motion == 17
                and self.gait == (follow_gait if native else 0x3002) and self.hes == 0
                and (not native or ((follow_mode == 0 or self.ooa in (1, 2, 3))
                                    and self.charge == 0 and self.sleep == 0))
                and 0 <= now - self.basic_at <= freshness
                and 0 <= now - self.motion_at <= freshness)

    def assist_blocker(self, now, exclusive, *, require_stationary=True, follow_mode=2, follow_gait=0x1001):
        if not exclusive:
            return "exclusive_control_unconfirmed"
        if not self.connected or self.error or not (0 <= now-self.basic_at <= .8 and 0 <= now-self.motion_at <= .3):
            return "robot_status_stale"
        if not valid_profile(follow_mode, follow_gait) or not valid_profile(self.mode, self.gait):
            return "unsupported_mode_or_gait"
        if self.motion != 17 or self.hes != 0 or self.charge != 0 or self.sleep != 0:
            return "robot_not_available"
        if follow_mode == 2 and self.ooa not in (0, 1, 2, 3):
            return "native_status_unavailable"
        if not require_stationary and not velocity_feedback_valid(self):
            return "test_velocity_invalid"
        if require_stationary and (self.stationary_since is None or now-self.stationary_since < .6):
            return "robot_not_stationary"
        return None

    def stand_blocker(self, now, *, require_lying=True):
        if not self.connected or self.error or not (0 <= now-self.basic_at <= .8 and 0 <= now-self.motion_at <= .3):
            return "robot_status_stale"
        if self.mode not in (0, 2) or self.gait not in (0, 0x1001, 0x1003):
            return "unsupported_mode_or_gait"
        if self.hes != 0 or self.charge != 0 or self.sleep != 0:
            return "robot_not_available"
        # This firmware reports resting/initial as 0; 4 is the documented lie state.
        if not require_lying and self.motion not in (0, 4, 1, 17):
            return "robot_not_available"
        if require_lying and self.motion not in (0, 4):
            return "stand_requires_lying"
        if not velocity_feedback_valid(self) or (require_lying and any(abs(v) > .03 for v in (self.vx, self.vy, self.wz))):
            return "robot_not_stationary"
        return None


def _integer(value):
    return value if type(value) is int else None


def _finite(value):
    return float(value) if type(value) in (int, float) and math.isfinite(value) else None


def update_state(old: RobotState, message: dict, now: float, *, native=False, follow_mode=2, follow_gait=0x1001) -> RobotState:
    items = message.get("Items")
    if not isinstance(items, dict):
        return old
    new = old
    kind, cmd = message.get("Type"), message.get("Command")
    if (kind, cmd) == (0x00100064, 0x00F00000) and isinstance(items.get("BasicStatus"), dict):
        basic = items["BasicStatus"]
        new = replace(old, mode=_integer(basic.get("ControlUsageMode")),
                      gait=_integer(basic.get("Gait")), hes=_integer(basic.get("HES")), basic_at=now,
                      ooa=_integer(basic.get("OOA")), charge=_integer(basic.get("Charge")),
                      sleep=_integer(basic.get("Sleep")))
    elif (kind, cmd) == (0x00100001, 0x00F00000) and isinstance(items.get("MotionStatus"), dict):
        motion = items["MotionStatus"]
        vx, vy, wz = (_finite(motion.get(k)) for k in ("LinearX", "LinearY", "AngularZ"))
        stationary = (all(v is not None and abs(v) <= .03 for v in (vx, vy, wz))
                      and motion.get("MotionState") == 17)
        since = (old.stationary_since if stationary and 0 <= now-old.motion_at <= .3 else None)
        new = replace(old, motion=_integer(motion.get("MotionState")), motion_at=now,
                      yaw=_finite(motion.get("Yaw")),
                      vx=vx, vy=vy, wz=wz, stationary_since=(since if since is not None else now) if stationary else None)
    else:
        return old
    # Even a short mode loss between two ROS ticks invalidates an armed session.
    if (new.mode != (follow_mode if native else 1) or new.motion != 17
            or new.gait != (follow_gait if native else 0x3002) or new.hes != 0
            or (native and ((follow_mode == 2 and new.ooa not in (1, 2, 3))
                            or new.charge != 0 or new.sleep != 0))):
        new = replace(new, fault_epoch=old.fault_epoch + 1)
    return new


class M20Session:
    """One socket owner. No auto reconnect or unsolicited mode/gait switches.

    A crashed upstream process is handled only while this session itself is
    alive. The chassis's own lost-command stop must still be verified on site.
    """
    def __init__(self, host: str, port: int, *, command_timeout: float = 0.2,
                 state_timeout: float = 0.8, enabled: bool = False, settings=None):
        self.host, self.port = host, port
        self.enabled = enabled
        self.settings = settings
        self.native = settings is not None and settings.native
        self.follow_mode = 2
        self.follow_gait = 0x1001
        self._assist_stage = None
        self.command_timeout, self.state_timeout = command_timeout, state_timeout
        self._state = RobotState()
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self._command = (0.0, 0.0, -math.inf, -1)
        self._assist_request = None
        self.assist_result = "not_requested"
        self.assist_sent_at = None
        self._sequence = 0
        self.last_sent = None
        self.last_wire = None
        self._test_confirmed_until = -math.inf
        self._test_unbounded = False
        self._test_command = None
        self._test_zero_until = -math.inf
        self.test_fault = False
        self._stand_request = None
        self.stand_result = "not_requested"

    def confirm_test_control(self, now):
        with self._lock:
            if not self.native or not self.settings.straight_test_enabled:
                return False
            self._test_unbounded = False
            self._test_confirmed_until = now + 60
            self.test_fault = False
            return True

    def test_confirmed(self, now):
        return (self.native and self.settings.straight_test_enabled
                and (self._test_unbounded or now < self._test_confirmed_until))

    def start_test_control(self, now, until):
        """Exchange scene confirmation for a locally supervised run.

        Called only by the explicit start service, never by a heartbeat or tick.
        The start must not clear an existing sender fault.
        """
        with self._lock:
            if (self.assist_result in ("queued", "awaiting_feedback") or not self.test_confirmed(now) or self.test_fault
                    or self._test_unbounded or not math.isfinite(now)
                    or (until is not None and (not math.isfinite(until) or not 0 < until-now <= 60))):
                return False
            self._test_unbounded = until is None
            if until is not None:
                self._test_confirmed_until = until
            return True

    def stop_test(self, now):
        self.cancel_stand()
        with self._lock:
            if self._test_command is not None:
                self._test_zero_until = now + .8
            self._test_command = None
            if self._test_unbounded:
                self._test_confirmed_until = -math.inf
            self._test_unbounded = False

    def set_test_axis(self, x, now, epoch, until, heartbeat_at=None, *, yaw=0.0):
        # heartbeat_at is accepted for legacy clients, never used for motion permission.
        # X and Yaw share one AXIS packet; validate their bounds independently
        # so a permitted turn can accompany forward motion.
        if (not all(math.isfinite(v) for v in (x, yaw, now))
                or not 0 <= x <= MAX_FORWARD_FRACTION or abs(yaw) > TEST_MAX_YAW_FRACTION
                or (until is not None and (not math.isfinite(until) or not 0 < until-now <= 60))):
            raise ValueError("invalid straight-test command")
        with self._lock:
            if until is None and not self._test_unbounded:
                raise ValueError("continuous test requires explicit start")
            self._test_command = (x, yaw, now, epoch, until, heartbeat_at)
            self._test_zero_until = now + .8

    def permitted_test_axis(self, now):
        return self.permitted_test_axes(now)[0]

    def permitted_test_axes(self, now):
        with self._lock:
            command = self._test_command
            if command is None:
                return 0.0, 0.0
            x, yaw, at, epoch, until, heartbeat_at = command
            if (self.assist_result in ("queued", "awaiting_feedback") or not self.test_confirmed(now) or self.test_fault
                    or robot_blocker(self._state, now, self.follow_mode, self.follow_gait)
                    or self._state.fault_epoch != epoch
                    or not 0 <= now-at <= self.command_timeout
                    or (until is not None and now >= until)):
                self.test_fault = True
                return 0.0, 0.0
            return x, yaw

    def select_follow_mode(self, mode, now, *, follow_gait=0x1001):
        """Invalidate old commands atomically; the next request waits for a stop."""
        if not valid_profile(mode, follow_gait):
            raise ValueError("invalid follow mode")
        self.cancel_stand()
        with self._lock:
            self.follow_mode = mode
            self.follow_gait = follow_gait
            self._assist_stage = None
            self._test_command = None
            self._test_unbounded = False
            self._test_confirmed_until = -math.inf
            self._test_zero_until = now + .8
            self._command = (0., 0., -math.inf, -1)
            self._assist_request = None
            self.assist_result = "not_requested"
            self.test_fault = False
            self._state = replace(self._state, fault_epoch=self._state.fault_epoch+1)

    def request_assist(self, now, *, require_stationary=False):
        with self._lock:
            if not self.native:
                return False, "native_backend_required"
            reason = self._state.assist_blocker(now, self.settings.exclusive or self.test_confirmed(now),
                                              require_stationary=require_stationary or not self.test_confirmed(now) or self.follow_gait == 0x1003 or self._state.gait == 0x1003,
                                              follow_mode=self.follow_mode, follow_gait=self.follow_gait)
            if reason:
                return False, reason
            if self.assist_result in ("queued", "awaiting_feedback"):
                return False, "command_pending"
            if self._state.ready(now, native=True, follow_mode=self.follow_mode, follow_gait=self.follow_gait):
                return True, self._ready_result()
            self._command = (0.0, 0.0, -math.inf, -1)
            self._assist_request = (now, self._state.fault_epoch)
            self._assist_require_stationary = require_stationary
            self.assist_result = "queued"
            return True, "native_mode_requested"

    def cancel_assist(self):
        self.cancel_stand()
        with self._lock:
            self._assist_request = None
            if self.assist_result in ("queued", "awaiting_feedback"):
                self.assist_result = "cancelled"
            self._assist_stage = None

    def assist_status(self):
        with self._lock:
            return self.assist_result

    def request_stand(self, now):
        with self._lock:
            if not self.native or not self.settings.straight_test_enabled:
                return False, "test_disabled"
            if not self.settings.exclusive or not self.test_confirmed(now):
                return False, "exclusive_control_unconfirmed"
            reason = self._state.stand_blocker(now)
            if reason:
                return False, reason
            if self._stand_request is not None or self.stand_result == "sent":
                return False, "stand_already_requested"
            if self._test_command is not None or self._assist_request is not None or self.assist_result in ("queued", "awaiting_feedback"):
                return False, "command_pending"
            self._command = (0., 0., -math.inf, -1)
            self._stand_request = now
            self.stand_result = "queued"
            return True, "stand_requested"

    def cancel_queued_stand(self):
        with self._lock:
            if self.stand_result == "sent":
                return False
            self._stand_request = None
            if self.stand_result == "queued":
                self.stand_result = "cancelled"
            return True

    def cancel_stand(self):
        with self._lock:
            self._stand_request = None
            if self.stand_result in ("queued", "sent"):
                self.stand_result = "cancelled"

    def stand_status(self):
        with self._lock:
            return self.stand_result

    def _stand_tick(self, sock, now):
        with self._lock:
            at = self._stand_request
            if at is None:
                return
            self._stand_request = None
            reason = self._state.stand_blocker(now)
            if (reason or not 0 <= now-at <= .2 or not self.test_confirmed(now)
                    or not self.settings.exclusive or self.test_fault):
                self.stand_result = reason or "stand_request_expired"
                return
            # One request, no retries; all subsequent gait/axis commands retain RL gates.
            self._send(sock, POSTURE, {"MotionParam": 1})
            self.stand_result = "sent"

    def wire_command(self, vx, wz):
        if not self.native:
            return VELOCITY, vx, wz
        if not self.settings.axis_ready:
            return AXIS, 0.0, 0.0
        # SI candidates are normalized explicitly. Never pass m/s as axis fractions.
        limit = self.settings.max_axis_fraction
        x = min(limit, max(0.0, vx/self.settings.linear_full_scale_mps))
        yaw = min(limit, max(-limit, wz/self.settings.angular_full_scale_rps))
        return AXIS, x, yaw

    def state(self) -> RobotState:
        with self._lock:
            return self._state

    def set_velocity(self, vx: float, wz: float, now: float, epoch: int):
        if not all(math.isfinite(x) for x in (vx, wz, now)) or not 0 <= vx <= 0.3 or abs(wz) > 0.3:
            raise ValueError("velocity outside commissioning limits")
        with self._lock:
            self._command = (vx, wz, now, epoch)

    def permitted_velocity(self, now: float | None = None) -> tuple[float, float]:
        with self._lock:
            vx, wz, at, epoch = self._command
            state = self._state
        if now is None:
            now = time.monotonic()
        if (self.assist_result in ("queued", "awaiting_feedback") or not self.enabled or not state.ready(now, self.state_timeout, native=self.native, follow_mode=self.follow_mode, follow_gait=self.follow_gait)
                or (self.native and (not self.settings.exclusive or not self.settings.stop_verified
                                     or not self.settings.axis_ready
                                     or not self.settings.native_avoidance_verified))
                or state.fault_epoch != epoch or not 0 <= now - at <= self.command_timeout):
            return 0.0, 0.0
        return vx, wz

    def start(self):
        if self._thread is not None:
            raise RuntimeError("session cannot be restarted; re-arm explicitly")
        self._thread = threading.Thread(target=self._run, name="m20s-session", daemon=True)
        self._thread.start()

    def close(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=4)

    def _send(self, sock, key, items):
        sock.sendall(encode(*key, items, self._sequence))
        self._sequence += 1

    def _ready_result(self):
        return ("native_avoidance_ready" if self.follow_mode == 2 else
                "stairs_mode_ready" if self.follow_gait == 0x1003 else "normal_mode_ready")

    def _mode_tick(self, sock, now):
        self._stand_tick(sock, now)
        # Single explicit request, rechecked on the socket thread. No automatic renewal.
        with self._lock:
            request = self._assist_request
            self._assist_request = None
            if request is not None:
                at, epoch = request
                reason = self._state.assist_blocker(now, self.settings.exclusive or self.test_confirmed(now),
                                                  require_stationary=getattr(self, "_assist_require_stationary", False)
                                                      or not self.test_confirmed(now) or self.follow_gait == 0x1003 or self._state.gait == 0x1003, follow_mode=self.follow_mode, follow_gait=self.follow_gait)
                if reason or not 0 <= now-at <= .5 or epoch != self._state.fault_epoch:
                    self.assist_result = reason or "mode_request_expired"
                else:
                    # Mode changes may reset the gait: negotiate in separate stages.
                    if self._state.mode != self.follow_mode:
                        self._send(sock, MODE, {"Mode": self.follow_mode})
                        self._assist_stage = "mode"
                    else:
                        if self._state.assist_blocker(now, True, follow_mode=self.follow_mode,
                                                      follow_gait=self.follow_gait):
                            self.assist_result = "robot_not_stationary"
                            return
                        self._send(sock, GAIT, {"GaitParam": self.follow_gait})
                        self._assist_stage = "gait"
                    self.assist_sent_at = now
                    self.assist_result = "awaiting_feedback"
            if self.assist_result == "awaiting_feedback":
                if now-self.assist_sent_at > 2:
                    self.assist_result = "native_mode_feedback_timeout"
                    return
                fresh = self._state.basic_at > self.assist_sent_at
                if fresh and self._state.ready(now, native=True, follow_mode=self.follow_mode,
                                                follow_gait=self.follow_gait):
                    self.assist_result = self._ready_result()
                elif (fresh and self._assist_stage == "mode" and self._state.mode == self.follow_mode
                      and self._state.gait != self.follow_gait
                      and self._state.assist_blocker(now, True, follow_mode=self.follow_mode,
                                                    follow_gait=self.follow_gait) is None):
                    self._send(sock, GAIT, {"GaitParam": self.follow_gait})
                    self._assist_stage = "gait"
                    self.assist_sent_at = now

    def _run(self):
        sock = None
        try:
            sock = socket.create_connection((self.host, self.port), timeout=2)
            # Match m20s_approach's live axis transport. Unix socket pairs are
            # also used by isolated tests and do not support this TCP option.
            if sock.family in (socket.AF_INET, socket.AF_INET6):
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.settimeout(0.1)
            with self._lock:
                self._state = replace(self._state, connected=True, error="")
            decoder = Decoder()
            next_heartbeat = next_velocity = next_query = 0.0
            while not self._stop.is_set():
                now = time.monotonic()
                if now >= next_heartbeat:
                    self._send(sock, HEARTBEAT, {})
                    next_heartbeat = now + 0.5
                if now >= next_query:
                    self._send(sock, MOTION_QUERY, {})
                    next_query = now + (0.1 if self.native else 0.5)
                if self.native:
                    self._mode_tick(sock, now)
                with self._lock:
                    test_output = self._test_command is not None or now < self._test_zero_until
                if (self.enabled or test_output) and now >= next_velocity:
                    vx, wz = self.permitted_velocity()
                    if test_output:
                        key = AXIS
                        x, yaw = self.permitted_test_axes(time.monotonic())
                    else:
                        key, x, yaw = self.wire_command(vx, wz)
                    self._send(sock, key, {"X": x, "Y": 0.0, "Z": 0.0,
                                          "Roll": 0.0, "Pitch": 0.0, "Yaw": yaw})
                    sent_vx, sent_wz = vx, wz
                    if test_output:
                        sent_vx = sent_wz = None
                    elif self.native:
                        sent_vx = x*self.settings.linear_full_scale_mps if self.settings.axis_ready else 0.0
                        sent_wz = yaw*self.settings.angular_full_scale_rps if self.settings.axis_ready else 0.0
                    self.last_sent = None if test_output else (sent_vx, sent_wz, now)
                    self.last_wire = {"type": key[0], "command": key[1], "x": x, "yaw": yaw,
                                      "units": "fraction" if self.native else "SI", "monotonic": now,
                                      "source": "straight_test" if test_output else "calibrated_follow"}
                    next_velocity = now + 0.05
                if not select.select([sock], [], [], 0.01)[0]:
                    continue
                chunk = sock.recv(65536)
                if not chunk:
                    raise ConnectionError("robot closed telemetry session")
                received = time.monotonic()
                for message in decoder.feed(chunk):
                    with self._lock:
                        self._state = update_state(self._state, message, received, native=self.native,
                                                   follow_mode=self.follow_mode, follow_gait=self.follow_gait)
        except (OSError, ValueError) as exc:
            with self._lock:
                self._state = replace(self._state, error=str(exc), fault_epoch=self._state.fault_epoch + 1)
        finally:
            if sock is not None:
                if self.enabled or self._test_command is not None or self._test_zero_until > -math.inf:
                    try:
                        for _ in range(3):
                            self._send(sock, AXIS if self.native else VELOCITY, {"X": 0.0, "Y": 0.0, "Z": 0.0,
                                                       "Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0})
                    except OSError:
                        pass
                sock.close()
            with self._lock:
                self._state = replace(self._state, connected=False, fault_epoch=self._state.fault_epoch + 1)
