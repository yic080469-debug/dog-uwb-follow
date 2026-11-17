"""Dual-port receive loop and 10 Hz shadow control cycle.

No ROS, no TCP/UDP client, no chassis command.  The only outputs are the
structured log, the health marker and (for tests) the returned snapshot.

Receive-side invariants (plan 1.1):
* identity (version / AnchorID / TagID) is checked for every frame before it
  can touch the target cache or the sequence baseline;
* a reader failure invalidates that anchor's cached observation immediately;
* a partially assembled frame older than the assembly timeout is rejected;
* a long gap, an implausible sequence reset or a backlog forces a short
  re-acquisition phase; no target is exposed until the required consecutive
  frames pass.
"""

from __future__ import annotations

import logging
import math
import os
import threading
import time
from collections import Counter, deque
from dataclasses import dataclass, field
from typing import Any, Callable, Mapping

from .config import AppConfig, AnchorConfig, config_summary
from .controller import FollowController, Phase, PlannedVelocity
from .geometry import (
    AnchorFix,
    FusionTracker,
    Observation,
    TargetEstimate,
    invalid_target,
    correct_measurement,
    observation_to_body,
)
from .health import HealthWriter
from .logging_setup import log_event
from .protocol import (
    FrameAssembler,
    HeartbeatFrame,
    LocationFrame,
    SequenceTracker,
)
from .serialport import ByteSource, PosixSerialSource, SerialAccessError, find_processes_using_device

REACQUIRE_FRAMES = 3
SESSION_GAP_S = 2.0
DEVICE_RESET_GAP_S = 1.0
DEVICE_RESET_LOW_SEQUENCE = 3
DEVICE_RESET_HIGH_SEQUENCE = 1000
MAX_READ_GAP_S = 5.0
BACKLOG_CHUNK_BYTES = 2048
DRAIN_LIMIT_BYTES = 256 * 1024
DRAIN_LIMIT_READS = 256
DRAIN_LIMIT_S = 0.3


class RateMeter:
    """Count of marks inside a sliding window, expressed per elapsed second.

    The divisor is the time actually observed, not the nominal window: two
    frames 25 ms apart followed by one second of silence must not keep
    reporting 40 Hz.
    """

    def __init__(self, window_s: float = 1.0, min_span_s: float = 0.2):
        self._window_s = window_s
        self._min_span_s = min_span_s
        self._times: deque[float] = deque()
        self._lock = threading.Lock()

    def mark(self, now: float) -> None:
        with self._lock:
            self._times.append(now)
            self._prune(now)

    def rate(self, now: float) -> float:
        with self._lock:
            self._prune(now)
            if not self._times:
                return 0.0
            span = now - self._times[0]
            if span < self._min_span_s:
                return 0.0
            return len(self._times) / span

    def count(self, now: float) -> int:
        with self._lock:
            self._prune(now)
            return len(self._times)

    def _prune(self, now: float) -> None:
        while self._times and now - self._times[0] > self._window_s:
            self._times.popleft()


class PortStats:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self.bytes_received = 0
        self.location_frames = 0
        self.target_frames = 0
        self.heartbeats = 0
        self.duplicates = 0
        self.stale = 0
        self.rejects: Counter[str] = Counter()
        self.reader_error: str | None = None
        self.last_rx: float | None = None

    def note_bytes(self, count: int, now: float) -> None:
        with self._lock:
            self.bytes_received += count
            self.last_rx = now

    def note_location(self) -> None:
        with self._lock:
            self.location_frames += 1

    def note_target(self) -> None:
        with self._lock:
            self.target_frames += 1

    def note_heartbeat(self) -> None:
        with self._lock:
            self.heartbeats += 1

    def note_duplicate(self) -> None:
        with self._lock:
            self.duplicates += 1

    def note_stale(self) -> None:
        with self._lock:
            self.stale += 1

    def note_reject(self, reason: str) -> None:
        with self._lock:
            self.rejects[reason] += 1

    def note_error(self, message: str) -> None:
        with self._lock:
            self.reader_error = message

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return {
                "bytes": self.bytes_received,
                "location_frames": self.location_frames,
                "target_frames": self.target_frames,
                "heartbeats": self.heartbeats,
                "duplicates": self.duplicates,
                "stale": self.stale,
                "rejects": dict(self.rejects),
                "reader_error": self.reader_error,
                "last_rx": self.last_rx,
            }


@dataclass
class _AnchorRuntime:
    config: AnchorConfig
    source: ByteSource
    assembler: FrameAssembler
    stats: PortStats
    frame_rate: RateMeter
    target_rate: RateMeter
    sequences: dict[tuple[int, int], SequenceTracker] = field(default_factory=dict)
    raw_location: LocationFrame | None = None
    target_location: LocationFrame | None = None
    latest_heartbeat: HeartbeatFrame | None = None
    last_accepted_at: float | None = None
    reacquire_remaining: int = 0
    reader_alive: bool = False
    thread: threading.Thread | None = None


@dataclass(frozen=True)
class AnchorView:
    name: str
    port: str
    configured_anchor_id: int | None
    anchor_id: int | None
    tag_id: int | None
    sequence_id: int | None
    data_age_ms: float | None
    raw_age_ms: float | None
    frame_rate_hz: float
    target_rate_hz: float
    frames_in_window: int
    target_frames_in_window: int
    distance_m: float | None
    azimuth_deg: int | None
    elevation_deg: int | None
    tag_status: int | None
    link_age_ms: float | None
    fix: AnchorFix | None
    reject_reason: str | None
    reader_error: str | None
    reader_alive: bool
    reacquire_remaining: int
    stats: Mapping[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class ControlSnapshot:
    now: float
    target: TargetEstimate
    planned: PlannedVelocity
    anchors: Mapping[str, AnchorView]


class ShadowRuntime:
    def __init__(
        self,
        config: AppConfig,
        *,
        clock: Callable[[], float] = time.monotonic,
        sources: Mapping[str, ByteSource] | None = None,
        logger: logging.Logger | None = None,
        health_path: str | None = None,
        drain_on_start: bool = True,
        reacquire_frames: int = REACQUIRE_FRAMES,
        session_gap_s: float = SESSION_GAP_S,
        device_reset_gap_s: float = DEVICE_RESET_GAP_S,
        max_read_gap_s: float = MAX_READ_GAP_S,
    ):
        self._config = config
        self._clock = clock
        self._logger = logger or logging.getLogger("uwb_follow")
        if not self._logger.handlers:
            self._logger.addHandler(logging.NullHandler())
        self._lock = threading.Lock()
        self._diag_lock = threading.Lock()
        self._stop = threading.Event()
        self._started = False
        self._drain_on_start = drain_on_start
        self._reacquire_frames = reacquire_frames
        self._session_gap_s = session_gap_s
        self._device_reset_gap_s = device_reset_gap_s
        self._max_read_gap_s = max_read_gap_s
        self._fusion_reset_pending = False

        self._anchors: dict[str, _AnchorRuntime] = {}
        for anchor in config.anchors:
            source = (sources or {}).get(anchor.name) or PosixSerialSource(anchor.serial_port)
            self._anchors[anchor.name] = _AnchorRuntime(
                config=anchor,
                source=source,
                assembler=FrameAssembler(),
                stats=PortStats(),
                frame_rate=RateMeter(),
                target_rate=RateMeter(),
            )

        self._calibration_ok = config.calibration_ok
        self._fusion = FusionTracker(config.fusion, freshness_s=config.control.freshness_ms / 1000.0)
        self._controller = FollowController(config.control)
        self._health = HealthWriter(
            health_path or os.environ.get("UWB_FOLLOW_HEALTH", "/tmp/uwb-follow/health"),
            logger=self._logger,
        )
        self._seen_anchor_ids: set[tuple[str, int]] = set()
        self._seen_tag_ids: set[int] = set()
        self._last_diag: dict[str, float] = {}
        self._last_id_reject: dict[str, tuple[int, str]] = {}
        self._last_summary_at: float | None = None
        self._last_phase: Phase | None = None
        self._last_target_valid: bool | None = None
        self._last_valid_target_at: float | None = None

    # ---------------------------------------------------------------- lifecycle
    def start(self) -> None:
        if self._started:
            return
        opened: list[_AnchorRuntime] = []
        try:
            for name, runtime in self._anchors.items():
                port = getattr(runtime.source, "port_path", None)
                if port:
                    if not os.path.isdir("/proc"):
                        self._diagnostic(
                            "no_proc",
                            "occupancy_check_unavailable",
                            anchor=name,
                            port=port,
                            detail="/proc not mounted; exclusive-open still applies",
                        )
                    holders = find_processes_using_device(port)
                    if holders:
                        detail = ", ".join(f"pid {ref.pid} ({ref.comm})" for ref in holders)
                        raise SerialAccessError(
                            f"{port} is already open by {detail}; refusing to start"
                        )
                runtime.source.open()
                opened.append(runtime)
        except Exception:
            for runtime in opened:
                runtime.source.close()
            raise
        self._started = True
        log_event(
            self._logger,
            logging.INFO,
            "startup",
            **config_summary(self._config),
            ports={name: runtime.config.serial_port for name, runtime in self._anchors.items()},
            reacquire_frames=self._reacquire_frames,
            session_gap_s=self._session_gap_s,
        )
        for name, runtime in self._anchors.items():
            runtime.reader_alive = True
            thread = threading.Thread(
                target=self._reader_loop,
                args=(name, runtime),
                name=f"uwb-reader-{name}",
                daemon=True,
            )
            runtime.thread = thread
            thread.start()

    def request_stop(self) -> None:
        self._stop.set()

    def close(self) -> None:
        was_started = self._started
        self._stop.set()
        for runtime in self._anchors.values():
            if runtime.thread is not None:
                runtime.thread.join(timeout=1.0)
        for runtime in self._anchors.values():
            runtime.source.close()
        self._started = False
        if was_started:
            log_event(self._logger, logging.INFO, "shutdown", motion_output_enabled=False)

    def __enter__(self) -> "ShadowRuntime":
        self.start()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    # ---------------------------------------------------------------- receive
    def _reader_loop(self, name: str, runtime: _AnchorRuntime) -> None:
        if self._drain_on_start:
            discarded = self._drain_source(runtime)
            if discarded:
                self._reset_session(name, runtime, "startup_backlog", reacquire=True)
                self._diagnostic(
                    f"drained:{name}",
                    "backlog_discarded",
                    anchor=name,
                    bytes=discarded,
                    detail="pre-existing bytes dropped before re-acquisition",
                )

        last_data_at: float | None = None
        while not self._stop.is_set():
            try:
                chunk = runtime.source.read(0.2)
            except Exception as exc:  # noqa: BLE001 - report and keep the other port alive
                if self._stop.is_set():
                    break
                self._fail_reader(name, runtime, exc)
                break
            now = self._clock()
            if chunk:
                if last_data_at is not None and now - last_data_at > self._max_read_gap_s:
                    self._reset_session(name, runtime, "read_stall", reacquire=True)
                if len(chunk) >= BACKLOG_CHUNK_BYTES:
                    self._reset_session(name, runtime, "backlog_chunk", reacquire=True)
                last_data_at = now
                try:
                    self.feed_bytes(name, chunk, now)
                except Exception as exc:  # noqa: BLE001 - parse failures are reader failures too
                    self._fail_reader(name, runtime, exc)
                    break

    def _drain_source(self, runtime: _AnchorRuntime) -> int:
        discarded = 0
        reads = 0
        deadline = self._clock() + DRAIN_LIMIT_S
        while reads < DRAIN_LIMIT_READS and discarded < DRAIN_LIMIT_BYTES:
            if self._clock() >= deadline:
                left = self._drain_remaining_hint(runtime)
                self._diagnostic(
                    f"drain_budget:{runtime.config.name}",
                    "backlog_drain_budget_exhausted",
                    anchor=runtime.config.name,
                    bytes=discarded,
                    detail=left,
                )
                break
            try:
                chunk = runtime.source.read(0.0)
            except Exception:  # noqa: BLE001 - surfaced by the caller's first real read
                break
            if not chunk:
                break
            discarded += len(chunk)
            reads += 1
        return discarded

    def _drain_remaining_hint(self, runtime: _AnchorRuntime) -> str:
        return "drain stopped at the byte/time cap; target stays invalid until re-acquired"

    def _fail_reader(self, name: str, runtime: _AnchorRuntime, exc: Exception) -> None:
        runtime.stats.note_error(str(exc))
        with self._lock:
            runtime.reader_alive = False
            runtime.raw_location = None
            runtime.target_location = None
            runtime.latest_heartbeat = None
            runtime.assembler.reset()
            runtime.sequences.clear()
            runtime.reacquire_remaining = self._reacquire_frames
            self._fusion_reset_pending = True
        log_event(
            self._logger,
            logging.ERROR,
            "serial_read_error",
            anchor=name,
            port=runtime.config.serial_port,
            error=str(exc),
            invalidated=True,
        )

    def feed_bytes(self, name: str, data: bytes, received_at: float | None = None) -> None:
        runtime = self._anchors[name]
        now = self._clock() if received_at is None else received_at
        runtime.stats.note_bytes(len(data), now)
        with self._lock:
            runtime.reader_alive = True
            output = runtime.assembler.feed(data, now)
        for reject in output.rejects:
            runtime.stats.note_reject(reject.reason)
            self._diagnostic(
                f"reject:{name}:{reject.reason}",
                "frame_rejected",
                anchor=name,
                reason=reject.reason,
                detail=reject.detail,
                raw=reject.raw.hex(),
            )
        for frame in output.frames:
            if isinstance(frame, LocationFrame):
                self._on_location(name, runtime, frame)
            else:
                self._on_heartbeat(name, runtime, frame)

    def _on_location(self, name: str, runtime: _AnchorRuntime, frame: LocationFrame) -> None:
        runtime.stats.note_location()
        runtime.frame_rate.mark(frame.received_at)

        with self._lock:
            runtime.raw_location = frame
        self._observe_ids(name, runtime, frame)

        reason = self._identity_reason(runtime.config, frame)
        if reason:
            runtime.stats.note_reject(reason)
            key = (frame.sequence_id, reason)
            if self._last_id_reject.get(name) != key:
                self._last_id_reject[name] = key
                self._diagnostic(
                    f"idreject:{name}:{reason}",
                    "frame_not_used",
                    anchor=name,
                    reason=reason,
                    sequence_id=frame.sequence_id,
                    version_id=frame.version_id,
                    version_hex=f"0x{frame.version_id:04x}",
                    anchor_id=frame.anchor_id,
                    tag_id=frame.tag_id,
                )
            return

        with self._lock:
            if (
                runtime.last_accepted_at is not None
                and frame.received_at - runtime.last_accepted_at >= self._session_gap_s
            ):
                self._reset_session_locked(runtime, "long_gap")
                runtime.raw_location = frame

            session = (frame.anchor_id, frame.tag_id)
            tracker = runtime.sequences.get(session)
            last_sequence = tracker.last if tracker is not None else None
            if (
                tracker is not None
                and last_sequence is not None
                and frame.sequence_id <= DEVICE_RESET_LOW_SEQUENCE
                and last_sequence > DEVICE_RESET_HIGH_SEQUENCE
                and runtime.last_accepted_at is not None
                and frame.received_at - runtime.last_accepted_at >= self._device_reset_gap_s
            ):
                self._reset_session_locked(runtime, "device_reset")
                runtime.raw_location = frame
                tracker = None
            if tracker is None:
                tracker = SequenceTracker()
                runtime.sequences[session] = tracker

            outcome = tracker.classify(frame.sequence_id)
            if outcome == "duplicate":
                runtime.stats.note_duplicate()
                if runtime.reacquire_remaining > 0:
                    runtime.reacquire_remaining = self._reacquire_frames
                return
            if outcome == "stale":
                runtime.stats.note_stale()
                if runtime.reacquire_remaining > 0:
                    runtime.reacquire_remaining = self._reacquire_frames
                self._diagnostic(
                    f"stale:{name}",
                    "stale_frame",
                    anchor=name,
                    sequence_id=frame.sequence_id,
                )
                return

            runtime.stats.note_target()
            runtime.target_rate.mark(frame.received_at)
            runtime.last_accepted_at = frame.received_at

            if runtime.reacquire_remaining > 0:
                runtime.reacquire_remaining -= 1
                remaining = runtime.reacquire_remaining
                if remaining > 0:
                    self._diagnostic(
                        f"reacquire:{name}",
                        "reacquiring",
                        anchor=name,
                        remaining=remaining,
                    )
                    return
                log_event(
                    self._logger,
                    logging.INFO,
                    "reacquired",
                    anchor=name,
                    sequence_id=frame.sequence_id,
                )
            runtime.target_location = frame

    def _on_heartbeat(self, name: str, runtime: _AnchorRuntime, frame: HeartbeatFrame) -> None:
        with self._lock:
            runtime.latest_heartbeat = frame
        runtime.stats.note_heartbeat()
        key = (name, frame.anchor_id)
        if key not in self._seen_anchor_ids:
            self._seen_anchor_ids.add(key)
            log_event(
                self._logger,
                logging.INFO,
                "anchor_id_observed",
                anchor=name,
                port=runtime.config.serial_port,
                anchor_id=frame.anchor_id,
                anchor_id_hex=f"0x{frame.anchor_id:08X}",
                source="0x2002",
            )

    def _observe_ids(self, name: str, runtime: _AnchorRuntime, frame: LocationFrame) -> None:
        key = (name, frame.anchor_id)
        if key not in self._seen_anchor_ids:
            self._seen_anchor_ids.add(key)
            log_event(
                self._logger,
                logging.INFO,
                "anchor_id_observed",
                anchor=name,
                port=runtime.config.serial_port,
                anchor_id=frame.anchor_id,
                anchor_id_hex=f"0x{frame.anchor_id:08X}",
                source="0x2001",
            )
        if frame.tag_id not in self._seen_tag_ids:
            self._seen_tag_ids.add(frame.tag_id)
            log_event(
                self._logger,
                logging.INFO,
                "tag_id_observed",
                anchor=name,
                tag_id=frame.tag_id,
                tag_id_hex=f"0x{frame.tag_id:08X}",
            )

    def _reset_session(
        self,
        name: str,
        runtime: _AnchorRuntime,
        reason: str,
        *,
        reacquire: bool,
    ) -> None:
        with self._lock:
            self._reset_session_locked(runtime, reason, reacquire=reacquire)
        self._diagnostic(
            f"session:{name}:{reason}",
            "session_reset",
            anchor=name,
            reason=reason,
            reacquire_frames=self._reacquire_frames if reacquire else 0,
        )

    def _reset_session_locked(
        self,
        runtime: _AnchorRuntime,
        reason: str,
        *,
        reacquire: bool = True,
    ) -> None:
        runtime.assembler.reset()
        runtime.sequences.clear()
        runtime.raw_location = None
        runtime.target_location = None
        runtime.last_accepted_at = None
        runtime.reacquire_remaining = self._reacquire_frames if reacquire else 0
        self._fusion_reset_pending = True

    # ---------------------------------------------------------------- control
    def tick(self, now: float | None = None) -> ControlSnapshot:
        live_clock = now is None
        fixes: list[AnchorFix] = []
        views: dict[str, AnchorView] = {}

        with self._lock:
            # Readers can accept a frame while this thread waits for the lock.
            # Timestamp the immutable snapshot after acquiring it so a newly
            # accepted frame cannot acquire a negative age and reset readiness.
            if live_clock:
                now = self._clock()
            if self._fusion_reset_pending:
                self._fusion.reset()
                self._controller.reset()
                self._fusion_reset_pending = False
            latest = {
                name: (
                    runtime.target_location,
                    runtime.raw_location,
                    runtime.latest_heartbeat,
                    runtime.reader_alive,
                    runtime.reacquire_remaining,
                    runtime.stats.snapshot(),
                    runtime.frame_rate.rate(now),
                    runtime.target_rate.rate(now),
                    runtime.frame_rate.count(now),
                    runtime.target_rate.count(now),
                )
                for name, runtime in self._anchors.items()
            }

        for name, runtime in self._anchors.items():
            (
                location,
                raw_location,
                heartbeat,
                reader_alive,
                reacquire_remaining,
                stats,
                frame_rate_hz,
                target_rate_hz,
                frames_in_window,
                target_frames_in_window,
            ) = latest[name]
            stats = dict(stats)
            stats["reader_alive"] = reader_alive
            fix: AnchorFix | None = None
            reject_reason: str | None = None
            if not reader_alive or stats.get("reader_error"):
                reject_reason = "reader_failed"
            elif raw_location is not None:
                reject_reason = self._identity_reason(runtime.config, raw_location)
            # The cached target has already passed the identity filter, so a
            # newer foreign frame must not suppress it; reject_reason above is
            # only reported for the raw diagnostics view.
            if location is not None and self._calibration_ok:
                fix = observation_to_body(
                    Observation(
                        anchor=name,
                        distance_m=location.distance_m,
                        azimuth_deg=float(location.azimuth_deg),
                        elevation_deg=float(location.elevation_deg),
                        received_at=location.received_at,
                        anchor_id=location.anchor_id,
                        tag_id=location.tag_id,
                    ),
                    runtime.config,
                    self._config.calibration,
                )
                if fix.valid:
                    fixes.append(fix)

            views[name] = AnchorView(
                name=name,
                port=runtime.config.serial_port,
                configured_anchor_id=runtime.config.anchor_id,
                anchor_id=raw_location.anchor_id if raw_location else None,
                tag_id=raw_location.tag_id if raw_location else None,
                sequence_id=raw_location.sequence_id if raw_location else None,
                data_age_ms=(now - location.received_at) * 1000.0 if location else None,
                raw_age_ms=(now - raw_location.received_at) * 1000.0 if raw_location else None,
                frame_rate_hz=frame_rate_hz,
                target_rate_hz=target_rate_hz,
                frames_in_window=frames_in_window,
                target_frames_in_window=target_frames_in_window,
                distance_m=raw_location.distance_m if raw_location else None,
                azimuth_deg=raw_location.azimuth_deg if raw_location else None,
                elevation_deg=raw_location.elevation_deg if raw_location else None,
                tag_status=raw_location.tag_status if raw_location else None,
                link_age_ms=(now - heartbeat.received_at) * 1000.0 if heartbeat else None,
                fix=fix,
                reject_reason=reject_reason,
                reader_error=stats.get("reader_error"),
                reader_alive=reader_alive,
                reacquire_remaining=reacquire_remaining,
                stats=stats,
            )

        fixes_tuple = tuple(fixes)
        if self._calibration_ok:
            target = self._fusion.update(fixes_tuple, now)
        else:
            target = invalid_target("uncalibrated", fixes_tuple)
        if target.valid:
            self._last_valid_target_at = now
        planned = self._controller.compute(target, self._calibration_ok, now)
        snapshot = ControlSnapshot(now=now, target=target, planned=planned, anchors=views)
        self._emit(snapshot)
        return snapshot

    def _identity_reason(self, anchor: AnchorConfig, frame: LocationFrame) -> str | None:
        if not frame.version_known:
            return "unknown_version"
        if anchor.anchor_id is not None and frame.anchor_id != anchor.anchor_id:
            return "anchor_id_mismatch"
        if self._config.target.tag_id is None:
            return "tag_not_configured"
        if frame.tag_id != self._config.target.tag_id:
            return "foreign_tag"
        return None

    # ---------------------------------------------------------------- output
    def payload(self, snapshot: ControlSnapshot) -> dict[str, Any]:
        target = snapshot.target
        target_age_ms = None
        if target.valid and target.updated_at is not None:
            target_age_ms = (snapshot.now - target.updated_at) * 1000.0
        if target.valid:
            no_valid_target_ms = 0.0
        elif self._last_valid_target_at is None:
            no_valid_target_ms = None
        else:
            no_valid_target_ms = (snapshot.now - self._last_valid_target_at) * 1000.0
        body = None
        if target.valid:
            body = {
                "x": _round(target.x),
                "y": _round(target.y),
                "distance_m": _round(target.distance_m),
                "bearing_deg": _round(math.degrees(target.bearing_rad)) if target.bearing_rad is not None else None,
                "raw_distance_m": _round(target.raw_distance_m),
                "raw_bearing_deg": _round(math.degrees(target.raw_bearing_rad))
                if target.raw_bearing_rad is not None
                else None,
            }
        anchors: dict[str, Any] = {}
        for name, view in snapshot.anchors.items():
            anchor = next(a for a in self._config.anchors if a.name == name)
            adjusted = None
            if (view.distance_m is not None and view.azimuth_deg is not None
                    and view.elevation_deg is not None and view.raw_age_ms is not None
                    and 0 <= view.raw_age_ms <= self._config.control.freshness_ms
                    and anchor.anchor_id is not None and view.anchor_id == anchor.anchor_id
                    and self._config.target.tag_id is not None
                    and view.tag_id == self._config.target.tag_id):
                distance, azimuth, elevation = correct_measurement(
                    view.distance_m, view.azimuth_deg, view.elevation_deg, anchor)
                if all(math.isfinite(v) for v in (distance, azimuth, elevation)):
                    adjusted = {"distance_m": _round(distance), "azimuth_deg": _round(azimuth),
                                "elevation_deg": _round(elevation),
                                "range_valid": 0 < view.distance_m and 0 < distance and anchor.min_range_m <= distance <= anchor.max_range_m,
                                "before_angle_table": True}
            anchors[name] = {
                "port": view.port,
                "configured_anchor_id": view.configured_anchor_id,
                "anchor_id": view.anchor_id,
                "tag_id": view.tag_id,
                "sequence_id": view.sequence_id,
                "frame_rate_hz": _round(view.frame_rate_hz, 1),
                "target_rate_hz": _round(view.target_rate_hz, 1),
                "frames_in_window": view.frames_in_window,
                "target_frames_in_window": view.target_frames_in_window,
                "data_age_ms": _round(view.data_age_ms, 1),
                "raw_age_ms": _round(view.raw_age_ms, 1),
                "distance_m": _round(view.distance_m),
                "azimuth_deg": view.azimuth_deg,
                "elevation_deg": view.elevation_deg,
                "reference_adjusted": adjusted,
                "reference_offsets": {"distance_m": anchor.distance_offset_m,
                    "azimuth_deg": anchor.azimuth_offset_deg,
                    "elevation_deg": anchor.elevation_offset_deg,
                    "azimuth_invert": anchor.azimuth_invert},
                "mount_yaw_deg": anchor.mount.yaw_deg,
                "calibrated": anchor.calibrated,
                "tag_status": view.tag_status,
                "link_age_ms": _round(view.link_age_ms, 1),
                "reject_reason": view.reject_reason,
                "reader_alive": view.reader_alive,
                "reader_error": view.reader_error,
                "reacquire_remaining": view.reacquire_remaining,
                "fix": None
                if view.fix is None
                else {
                    "valid": view.fix.valid,
                    "x": _round(view.fix.x),
                    "y": _round(view.fix.y),
                    "quality": _round(view.fix.quality),
                    "angle_tier": view.fix.angle_tier,
                    "reason": view.fix.reason,
                },
                "stats": view.stats,
            }
        return {
            "mode": self._config.mode,
            "calibration": "ok" if self._calibration_ok else "uncalibrated",
            "phase": snapshot.planned.phase.value,
            "target_valid": target.valid,
            "target_reason": target.reason,
            "target_age_ms": _round(target_age_ms, 1),
            "no_valid_target_ms": _round(no_valid_target_ms, 1),
            "body": body,
            "target_quality": _round(target.quality),
            "sources": list(target.sources),
            "smoothed": target.smoothed,
            "planned": {
                "vx": _round(snapshot.planned.vx, 4),
                "wz": _round(snapshot.planned.wz, 4),
            },
            "blocked": list(snapshot.planned.blocked),
            "motion_output_enabled": False,
            "anchors": anchors,
        }

    def _emit(self, snapshot: ControlSnapshot) -> None:
        planned = snapshot.planned
        if self._last_phase != planned.phase:
            log_event(
                self._logger,
                logging.INFO,
                "phase_change",
                previous=None if self._last_phase is None else self._last_phase.value,
                current=planned.phase.value,
                reason=planned.reason,
            )
            self._last_phase = planned.phase

        if self._last_target_valid is not None and snapshot.target.valid != self._last_target_valid:
            log_event(
                self._logger,
                logging.INFO,
                "target_acquired" if snapshot.target.valid else "target_lost",
                reason=snapshot.target.reason,
                sources=list(snapshot.target.sources),
                motion_output_enabled=False,
            )
        self._last_target_valid = snapshot.target.valid

        if self._last_summary_at is None or snapshot.now - self._last_summary_at >= 1.0:
            log_event(self._logger, logging.INFO, "control", **self.payload(snapshot))
            self._last_summary_at = snapshot.now
        else:
            self._logger.debug(
                {
                    "event": "control_tick",
                    "phase": planned.phase.value,
                    "vx": _round(planned.vx, 4),
                    "wz": _round(planned.wz, 4),
                    "blocked": list(planned.blocked),
                    "motion_output_enabled": False,
                }
            )

        self._health.update(
            phase=planned.phase.value,
            target_valid=snapshot.target.valid,
            calibration="ok" if self._calibration_ok else "uncalibrated",
            motion_output_enabled=False,
            ports={
                name: {
                    "reader_alive": view.reader_alive,
                    "reader_error": view.reader_error,
                    "reacquire_remaining": view.reacquire_remaining,
                }
                for name, view in snapshot.anchors.items()
            },
        )

    def _diagnostic(self, key: str, event: str, **fields: Any) -> None:
        now = self._clock()
        with self._diag_lock:
            last = self._last_diag.get(key)
            if last is not None and now - last < 5.0:
                return
            self._last_diag[key] = now
        log_event(self._logger, logging.WARNING, event, **fields)

    # ---------------------------------------------------------------- loop
    def _all_readers_dead(self) -> bool:
        if not self._started:
            return False
        return all(not runtime.reader_alive for runtime in self._anchors.values())

    def run_forever(self, max_seconds: float | None = None) -> int:
        period = 1.0 / self._config.control.control_hz
        begin = self._clock()
        deadline = begin
        code = 0
        while not self._stop.is_set():
            now = self._clock()
            self.tick(now)
            if max_seconds is not None and now - begin >= max_seconds:
                break
            if self._all_readers_dead():
                errors = {
                    name: runtime.stats.snapshot()["reader_error"]
                    for name, runtime in self._anchors.items()
                }
                log_event(self._logger, logging.CRITICAL, "all_serial_readers_failed", errors=errors)
                code = 4
                break
            deadline += period
            sleep_for = deadline - self._clock()
            if sleep_for > 0:
                self._stop.wait(sleep_for)
            else:
                self._diagnostic("loop_overrun", "loop_overrun", late_ms=_round(-sleep_for * 1000.0, 1))
                deadline = self._clock()
        return code


def _round(value: float | None, digits: int = 3) -> float | None:
    if value is None:
        return None
    return round(value, digits)
