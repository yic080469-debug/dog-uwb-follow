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

SYNC = bytes.fromhex("eb91eb90")
HEARTBEAT = (0x00100064, 0x00000005)
MOTION_QUERY = (0x00100001, 0x00F00000)
VELOCITY = (0x00100001, 0x00110002)
MODE = (0x00100002, 0x00500002)
GAIT = (0x00100001, 0x00300002)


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

    def ready(self, now: float, freshness: float = 0.8) -> bool:
        return (self.connected and not self.error and self.mode == 1 and self.motion == 17
                and self.gait == 0x3002 and self.hes == 0
                and 0 <= now - self.basic_at <= freshness
                and 0 <= now - self.motion_at <= freshness)


def _integer(value):
    return value if type(value) is int else None


def _finite(value):
    return float(value) if type(value) in (int, float) and math.isfinite(value) else None


def update_state(old: RobotState, message: dict, now: float) -> RobotState:
    items = message.get("Items")
    if not isinstance(items, dict):
        return old
    new = old
    kind, cmd = message.get("Type"), message.get("Command")
    if (kind, cmd) == (0x00100064, 0x00F00000) and isinstance(items.get("BasicStatus"), dict):
        basic = items["BasicStatus"]
        new = replace(old, mode=_integer(basic.get("ControlUsageMode")),
                      gait=_integer(basic.get("Gait")), hes=_integer(basic.get("HES")), basic_at=now)
    elif (kind, cmd) == (0x00100001, 0x00F00000) and isinstance(items.get("MotionStatus"), dict):
        motion = items["MotionStatus"]
        new = replace(old, motion=_integer(motion.get("MotionState")), motion_at=now,
                      vx=_finite(motion.get("LinearX")), wz=_finite(motion.get("AngularZ")))
    else:
        return old
    # Even a short mode loss between two ROS ticks invalidates an armed session.
    if new.mode != 1 or new.motion != 17 or new.gait != 0x3002 or new.hes != 0:
        new = replace(new, fault_epoch=old.fault_epoch + 1)
    return new


class M20Session:
    """One socket owner. No auto reconnect or unsolicited mode/gait switches.

    A crashed upstream process is handled only while this session itself is
    alive. The chassis's own lost-command stop must still be verified on site.
    """
    def __init__(self, host: str, port: int, *, command_timeout: float = 0.2,
                 state_timeout: float = 0.8, enabled: bool = False):
        self.host, self.port = host, port
        self.enabled = enabled
        self.command_timeout, self.state_timeout = command_timeout, state_timeout
        self._state = RobotState()
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self._command = (0.0, 0.0, -math.inf, -1)
        self._requests = []
        self._sequence = 0
        self.last_sent = None

    def state(self) -> RobotState:
        with self._lock:
            return self._state

    def set_velocity(self, vx: float, wz: float, now: float, epoch: int):
        if not all(math.isfinite(x) for x in (vx, wz, now)) or not 0 <= vx <= 0.3 or abs(wz) > 0.3:
            raise ValueError("velocity outside commissioning limits")
        with self._lock:
            self._command = (vx, wz, now, epoch)

    def permitted_velocity(self, now: float) -> tuple[float, float]:
        with self._lock:
            vx, wz, at, epoch = self._command
            state = self._state
        if (not self.enabled or not state.ready(now, self.state_timeout)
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

    def _run(self):
        sock = None
        try:
            sock = socket.create_connection((self.host, self.port), timeout=2)
            sock.settimeout(0.1)
            with self._lock:
                self._state = replace(self._state, connected=True, error="")
            decoder = Decoder()
            next_heartbeat = next_velocity = 0.0
            while not self._stop.is_set():
                now = time.monotonic()
                if now >= next_heartbeat:
                    self._send(sock, HEARTBEAT, {})
                    self._send(sock, MOTION_QUERY, {})
                    next_heartbeat = now + 0.5
                if self.enabled and now >= next_velocity:
                    vx, wz = self.permitted_velocity(now)
                    self._send(sock, VELOCITY, {"X": vx, "Y": 0.0, "Z": 0.0,
                                                "Roll": 0.0, "Pitch": 0.0, "Yaw": wz})
                    self.last_sent = (vx, wz, now)
                    next_velocity = now + 0.05
                if not select.select([sock], [], [], 0.01)[0]:
                    continue
                chunk = sock.recv(65536)
                if not chunk:
                    raise ConnectionError("robot closed telemetry session")
                received = time.monotonic()
                for message in decoder.feed(chunk):
                    with self._lock:
                        self._state = update_state(self._state, message, received)
        except (OSError, ValueError) as exc:
            with self._lock:
                self._state = replace(self._state, error=str(exc), fault_epoch=self._state.fault_epoch + 1)
        finally:
            if sock is not None:
                if self.enabled:
                    try:
                        for _ in range(3):
                            self._send(sock, VELOCITY, {"X": 0.0, "Y": 0.0, "Z": 0.0,
                                                       "Roll": 0.0, "Pitch": 0.0, "Yaw": 0.0})
                    except OSError:
                        pass
                sock.close()
            with self._lock:
                self._state = replace(self._state, connected=False, fault_epoch=self._state.fault_epoch + 1)
