"""Incremental framing and parsing for the ALX AOA UART protocol.

Source: 单基站&双基站&四基站 规格书 V2.1, section 6.
All multi-byte fields are big-endian.  PacketLength counts the whole frame,
including the four header bytes: a positioning frame is 0x0025 == 37 bytes.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable

HEADER = b"\xff\xff\xff\xff"
LOCATION_CMD = 0x2001
HEARTBEAT_CMD = 0x2002
LOCATION_FRAME_LEN = 0x0025
HEARTBEAT_FRAME_LEN = 0x0010
# The V2.1 specification documents 0x0100, but the firmware on the dog sends
# 0x0102 for every positioning frame (captured 2026-11-06 on both UARTs).  The
# wire layout is byte-identical: 37-byte frame, XOR at byte 36, batch counter
# advancing at 40 Hz.  Accept both rather than dropping real positions.
LOCATION_VERSIONS = frozenset({0x0100, 0x0102})
HEARTBEAT_VERSIONS = frozenset({0x0101, 0x0102})
MIN_FRAME_LEN = 10
MAX_FRAME_LEN = 0x0100
MAX_BUFFER_BYTES = 4096
DEFAULT_ASSEMBLY_TIMEOUT_S = 0.5
_HEADER_KEEP = len(HEADER) - 1


def xor_checksum(payload: bytes) -> int:
    value = 0
    for byte in payload:
        value ^= byte
    return value


@dataclass(frozen=True)
class LocationFrame:
    sequence_id: int
    version_id: int
    anchor_id: int
    tag_id: int
    distance_cm: int
    distance_m: float
    azimuth_deg: int
    elevation_deg: int
    tag_status: int
    batch_sn: int
    reserve: bytes
    received_at: float
    raw: bytes

    @property
    def version_known(self) -> bool:
        return self.version_id in LOCATION_VERSIONS


@dataclass(frozen=True)
class HeartbeatFrame:
    sequence_id: int
    version_id: int
    anchor_id: int
    received_at: float
    raw: bytes

    @property
    def version_known(self) -> bool:
        return self.version_id in HEARTBEAT_VERSIONS


@dataclass(frozen=True)
class FrameReject:
    reason: str
    detail: str
    raw: bytes


@dataclass(frozen=True)
class AssembleOutput:
    frames: tuple[LocationFrame | HeartbeatFrame, ...]
    rejects: tuple[FrameReject, ...]


EMPTY_OUTPUT = AssembleOutput((), ())


class FrameAssembler:
    """Byte-stream to frame converter with bounded resynchronisation.

    Every buffered byte keeps the arrival time of the read that delivered it.
    A frame whose first byte is older than ``assembly_timeout_s`` is rejected
    instead of being completed with a fresh timestamp: otherwise a partial
    frame from ten seconds ago would look like a new position.
    """

    def __init__(
        self,
        max_buffer: int = MAX_BUFFER_BYTES,
        assembly_timeout_s: float = DEFAULT_ASSEMBLY_TIMEOUT_S,
    ):
        if max_buffer < MAX_FRAME_LEN:
            raise ValueError("max_buffer must be larger than MAX_FRAME_LEN")
        self._buffer = bytearray()
        # (start, end, received_at) per appended read, in buffer offsets.
        self._segments: list[list[float]] = []
        self._max_buffer = max_buffer
        self._assembly_timeout_s = assembly_timeout_s
        self.noise_bytes = 0

    @property
    def buffered_bytes(self) -> int:
        return len(self._buffer)

    @property
    def oldest_arrival(self) -> float | None:
        return self._time_at(0)

    def reset(self) -> None:
        self._buffer.clear()
        self._segments.clear()

    def feed(self, data: bytes, received_at: float) -> AssembleOutput:
        if not data:
            return EMPTY_OUTPUT
        self._append(data, received_at)
        overflow = self._drop_overflow()
        frames: list[LocationFrame | HeartbeatFrame] = []
        rejects: list[FrameReject] = []
        if overflow:
            rejects.append(FrameReject("buffer_overflow", "dropped leading bytes", b""))

        while True:
            index = self._buffer.find(HEADER)
            if index < 0:
                self._drop_unframed_prefix(keep=_HEADER_KEEP)
                break
            if index:
                self._drop_unframed_prefix(keep=len(self._buffer) - index)
            if len(self._buffer) < 6:
                break

            started_at = self._time_at(0)
            if (
                started_at is not None
                and received_at - started_at > self._assembly_timeout_s
            ):
                rejects.append(
                    FrameReject(
                        "assembly_timeout",
                        f"frame started {received_at - started_at:.3f}s before completion",
                        bytes(self._buffer[:4]),
                    )
                )
                self._consume(len(HEADER))
                continue

            length = int.from_bytes(self._buffer[4:6], "big")
            if length < MIN_FRAME_LEN or length > MAX_FRAME_LEN:
                rejects.append(
                    FrameReject("invalid_length", f"packet_length={length}", bytes(self._buffer[:6]))
                )
                self._consume(len(HEADER))
                continue
            if len(self._buffer) < length:
                break

            raw = bytes(self._buffer[:length])
            command = int.from_bytes(raw[8:10], "big")
            if command == LOCATION_CMD:
                if length != LOCATION_FRAME_LEN:
                    rejects.append(
                        FrameReject(
                            "invalid_length",
                            f"location frame length {length} != {LOCATION_FRAME_LEN}",
                            raw[:6],
                        )
                    )
                    self._consume(len(HEADER))
                    continue
                if xor_checksum(raw[:36]) != raw[36]:
                    rejects.append(
                        FrameReject(
                            "checksum",
                            f"xor {raw[36]:#04x} != {xor_checksum(raw[:36]):#04x}",
                            raw[:6],
                        )
                    )
                    self._consume(len(HEADER))
                    continue
                frames.append(_parse_location(raw, received_at))
            elif command == HEARTBEAT_CMD:
                if length != HEARTBEAT_FRAME_LEN:
                    rejects.append(
                        FrameReject(
                            "invalid_length",
                            f"heartbeat frame length {length} != {HEARTBEAT_FRAME_LEN}",
                            raw[:6],
                        )
                    )
                    self._consume(len(HEADER))
                    continue
                frames.append(_parse_heartbeat(raw, received_at))
            else:
                rejects.append(
                    FrameReject("unknown_command", f"request_command={command:#06x}", raw[:6])
                )
                self._consume(len(HEADER))
                continue
            self._consume(length)

        return AssembleOutput(tuple(frames), tuple(rejects))

    def _append(self, data: bytes, received_at: float) -> None:
        start = len(self._buffer)
        self._buffer.extend(data)
        end = len(self._buffer)
        if self._segments and self._segments[-1][1] == start and self._segments[-1][2] == received_at:
            self._segments[-1][1] = end
        else:
            self._segments.append([float(start), float(end), received_at])

    def _consume(self, count: int) -> None:
        count = min(count, len(self._buffer))
        if count <= 0:
            return
        del self._buffer[:count]
        remaining: list[list[float]] = []
        for start, end, received_at in self._segments:
            start -= count
            end -= count
            if end <= 0:
                continue
            remaining.append([max(0.0, start), end, received_at])
        self._segments = remaining

    def _time_at(self, index: int) -> float | None:
        for start, end, received_at in self._segments:
            if start <= index < end:
                return received_at
        return None

    def _drop_unframed_prefix(self, keep: int) -> None:
        drop = len(self._buffer) - keep
        if drop > 0:
            self._consume(drop)
            self.noise_bytes += drop

    def _drop_overflow(self) -> bool:
        if len(self._buffer) <= self._max_buffer:
            return False
        drop = len(self._buffer) - self._max_buffer
        self._consume(drop)
        self.noise_bytes += drop
        return True


def _parse_location(raw: bytes, received_at: float) -> LocationFrame:
    return LocationFrame(
        sequence_id=int.from_bytes(raw[6:8], "big"),
        version_id=int.from_bytes(raw[10:12], "big"),
        anchor_id=int.from_bytes(raw[12:16], "big"),
        tag_id=int.from_bytes(raw[16:20], "big"),
        distance_cm=int.from_bytes(raw[20:24], "big"),
        distance_m=int.from_bytes(raw[20:24], "big") / 100.0,
        azimuth_deg=int.from_bytes(raw[24:26], "big", signed=True),
        elevation_deg=int.from_bytes(raw[26:28], "big", signed=True),
        tag_status=int.from_bytes(raw[28:30], "big"),
        batch_sn=int.from_bytes(raw[30:32], "big"),
        reserve=raw[32:36],
        received_at=received_at,
        raw=raw,
    )


def _parse_heartbeat(raw: bytes, received_at: float) -> HeartbeatFrame:
    return HeartbeatFrame(
        sequence_id=int.from_bytes(raw[6:8], "big"),
        version_id=int.from_bytes(raw[10:12], "big"),
        anchor_id=int.from_bytes(raw[12:16], "big"),
        received_at=received_at,
        raw=raw,
    )


class SequenceTracker:
    """16-bit sequence handling with duplicate and stale detection.

    A duplicate must not refresh the target timestamp.  Stale frames (more
    than half the sequence space behind) are rejected so a buffered old frame
    cannot pull the estimate backwards.
    """

    def __init__(self) -> None:
        self._last: int | None = None

    @property
    def last(self) -> int | None:
        return self._last

    def classify(self, sequence_id: int) -> str:
        if not 0 <= sequence_id <= 0xFFFF:
            raise ValueError("sequence_id must fit in uint16")
        if self._last is None:
            self._last = sequence_id
            return "new"
        delta = (sequence_id - self._last) & 0xFFFF
        if delta == 0:
            return "duplicate"
        if delta < 0x8000:
            self._last = sequence_id
            return "new"
        return "stale"


def iter_frames(output: AssembleOutput) -> Iterable[LocationFrame | HeartbeatFrame]:
    return output.frames
