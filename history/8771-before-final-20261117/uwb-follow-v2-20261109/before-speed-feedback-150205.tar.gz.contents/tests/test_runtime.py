from __future__ import annotations

import json
import logging
import math
import tempfile
import time
import unittest
from pathlib import Path
from unittest import mock

from helpers import (
    FakeClock,
    OpenFailSource,
    QueueSource,
    config_dict,
    heartbeat_bytes,
    location_bytes,
    make_config,
    with_anchor,
)
from uwb_follow.logging_setup import null_logger
from uwb_follow.runtime import ShadowRuntime
from uwb_follow.serialport import ProcessRef, SerialAccessError, find_processes_using_device


class CaptureHandler(logging.Handler):
    def __init__(self) -> None:
        super().__init__()
        self.payloads: list[dict] = []

    def emit(self, record: logging.LogRecord) -> None:
        if isinstance(record.msg, dict):
            self.payloads.append(dict(record.msg))


class PortedQueueSource(QueueSource):
    port_path = "/dev/ttyS1"


def build_runtime(config=None, *, clock=None, logger=None, health_path=None, sources=None, **kwargs):
    config = config or make_config()
    clock = clock or FakeClock()
    logger = logger or null_logger("uwb_follow_runtime_test")
    if health_path is None:
        health_path = str(Path(tempfile.mkdtemp()) / "health")
    kwargs.setdefault("drain_on_start", False)
    return ShadowRuntime(
        config,
        clock=clock,
        sources=sources or {},
        logger=logger,
        health_path=health_path,
        **kwargs,
    )


class ShadowTargetTest(unittest.TestCase):
    def test_live_snapshot_timestamps_after_reader_lock(self):
        clock = FakeClock(1000.0)
        runtime = build_runtime(clock=clock)
        real_lock = runtime._lock
        # Simulate a frame accepted between a caller's time sample and its
        # acquisition of the runtime lock, without depending on thread timing.
        class SnapshotLock:
            def __enter__(self):
                runtime._lock = real_lock
                clock.advance(.025)
                runtime.feed_bytes("A", location_bytes(sequence_id=1,
                    distance_cm=250, azimuth_deg=0, elevation_deg=0), clock.now)
            def __exit__(self, *args):
                pass
        runtime._lock = SnapshotLock()
        snapshot = runtime.tick()
        self.assertEqual(snapshot.now, clock.now)
        self.assertEqual(snapshot.anchors["A"].data_age_ms, 0)
        self.assertTrue(snapshot.target.valid)
        runtime.close()

    def test_reference_preview_does_not_certify_calibration_or_replace_raw_data(self):
        config = make_config(calibration={"calibrated": False, "distance_is_slant": None})
        from dataclasses import replace
        config = replace(config, anchors=tuple(replace(a, calibrated=False, distance_offset_m=-.33,
            azimuth_offset_deg=1., elevation_offset_deg=-23.) if a.name == "B" else a for a in config.anchors))
        clock = FakeClock()
        runtime = build_runtime(config, clock=clock)
        try:
            runtime.feed_bytes("B", location_bytes(anchor_id=0xAAA3, distance_cm=233,
                azimuth_deg=-1, elevation_deg=23))
            snapshot = runtime.tick()
            anchor = runtime.payload(snapshot)["anchors"]["B"]
            self.assertEqual(anchor["distance_m"], 2.33)
            self.assertEqual(anchor["azimuth_deg"], -1)
            self.assertEqual(anchor["reference_adjusted"]["distance_m"], 2.)
            self.assertEqual(anchor["reference_adjusted"]["azimuth_deg"], 0.)
            self.assertEqual(anchor["reference_adjusted"]["elevation_deg"], 0.)
            self.assertFalse(snapshot.target.valid)
            self.assertEqual(snapshot.planned.vx, 0.)
            clock.advance(.4)
            self.assertIsNone(runtime.payload(runtime.tick())["anchors"]["B"]["reference_adjusted"])
            runtime.feed_bytes("B", location_bytes(anchor_id=0xAAA3, tag_id=0xBBB1, sequence_id=12))
            self.assertIsNone(runtime.payload(runtime.tick())["anchors"]["B"]["reference_adjusted"])
        finally:
            runtime.close()

    def test_single_anchor_plans_velocity_but_never_outputs(self) -> None:
        runtime = build_runtime()
        runtime.feed_bytes("A", location_bytes(distance_cm=250, azimuth_deg=0, elevation_deg=0))
        snapshot = runtime.tick()
        self.assertTrue(snapshot.target.valid)
        self.assertAlmostEqual(snapshot.target.x or 0.0, 2.5, places=6)
        self.assertGreater(snapshot.planned.vx, 0.0)
        self.assertIn("shadow_mode", snapshot.planned.blocked)
        self.assertFalse(snapshot.planned.motion_output_enabled)
        runtime.close()

    def test_heartbeat_keeps_link_but_not_target(self) -> None:
        runtime = build_runtime()
        runtime.feed_bytes("A", heartbeat_bytes())
        snapshot = runtime.tick()
        self.assertFalse(snapshot.target.valid)
        self.assertEqual(snapshot.target.reason, "no_fresh_fix")
        self.assertEqual(snapshot.planned.vx, 0.0)
        anchor = snapshot.anchors["A"]
        self.assertIsNotNone(anchor.link_age_ms)
        self.assertIsNone(anchor.data_age_ms)
        self.assertEqual(anchor.stats["heartbeats"], 1)
        runtime.close()

    def test_foreign_tag_never_takes_over(self) -> None:
        runtime = build_runtime()
        runtime.feed_bytes("A", location_bytes(tag_id=0x0000BBB1))
        snapshot = runtime.tick()
        self.assertEqual(snapshot.anchors["A"].reject_reason, "foreign_tag")
        self.assertFalse(snapshot.target.valid)
        self.assertEqual(snapshot.planned.vx, 0.0)
        runtime.close()

    def test_anchor_id_mismatch_is_rejected(self) -> None:
        runtime = build_runtime()
        runtime.feed_bytes("A", location_bytes(anchor_id=0x0000AAA3))
        snapshot = runtime.tick()
        self.assertEqual(snapshot.anchors["A"].reject_reason, "anchor_id_mismatch")
        self.assertFalse(snapshot.target.valid)
        runtime.close()

    def test_unconfigured_tag_is_not_followed(self) -> None:
        runtime = build_runtime(
            make_config(
                target={"tag_id": None},
                calibration={"calibrated": False, "distance_is_slant": None},
            )
        )
        runtime.feed_bytes("A", location_bytes())
        snapshot = runtime.tick()
        self.assertEqual(snapshot.anchors["A"].reject_reason, "tag_not_configured")
        self.assertFalse(snapshot.target.valid)
        self.assertEqual(snapshot.planned.phase.value, "uncalibrated")
        self.assertEqual(snapshot.planned.vx, 0.0)
        runtime.close()

    def test_unknown_version_is_diagnostic_only(self) -> None:
        runtime = build_runtime()
        runtime.feed_bytes("A", location_bytes(version=0x0200))
        snapshot = runtime.tick()
        self.assertEqual(snapshot.anchors["A"].reject_reason, "unknown_version")
        self.assertFalse(snapshot.target.valid)
        runtime.close()

    def test_captured_firmware_frame_reaches_the_target(self) -> None:
        real = bytes.fromhex(
            "FFFFFFFF002537AC200101020000153C0000153B0000010B003C000E12340730C700000075"
        )
        config = make_config(
            **with_anchor(config_dict(target={"tag_id": 5435}), "A", anchor_id=5436)
        )
        runtime = build_runtime(config)
        runtime.feed_bytes("A", real)
        snapshot = runtime.tick()
        anchor = snapshot.anchors["A"]
        self.assertIsNone(anchor.reject_reason)
        self.assertEqual(anchor.stats["target_frames"], 1)
        self.assertTrue(snapshot.target.valid)
        self.assertAlmostEqual(snapshot.target.distance_m or 0.0, 2.67 * math.cos(math.radians(14)), places=6)
        runtime.close()

    def test_uncalibrated_runtime_refuses_velocity(self) -> None:
        runtime = build_runtime(make_config(calibration={"calibrated": False, "distance_is_slant": None}))
        runtime.feed_bytes("A", location_bytes())
        snapshot = runtime.tick()
        self.assertEqual(snapshot.target.reason, "uncalibrated")
        self.assertEqual(snapshot.planned.phase.value, "uncalibrated")
        self.assertEqual((snapshot.planned.vx, snapshot.planned.wz), (0.0, 0.0))
        self.assertIsNone(snapshot.anchors["A"].fix)
        runtime.close()


class SequenceAndFreshnessTest(unittest.TestCase):
    def test_duplicate_does_not_refresh_target_age(self) -> None:
        clock = FakeClock(1000.0)
        runtime = build_runtime(clock=clock)
        frame = location_bytes(sequence_id=10, distance_cm=250, elevation_deg=0)
        runtime.feed_bytes("A", frame)
        runtime.tick()
        clock.advance(0.2)
        runtime.feed_bytes("A", frame)
        snapshot = runtime.tick()
        self.assertTrue(snapshot.target.valid)
        age_ms = (snapshot.now - (snapshot.target.updated_at or snapshot.now)) * 1000.0
        self.assertGreaterEqual(age_ms, 199.0)
        self.assertEqual(snapshot.anchors["A"].stats["duplicates"], 1)
        clock.advance(0.15)
        snapshot = runtime.tick()
        self.assertFalse(snapshot.target.valid)
        self.assertEqual(snapshot.planned.vx, 0.0)
        runtime.close()

    def test_sequence_wrap_is_accepted(self) -> None:
        runtime = build_runtime()
        runtime.feed_bytes("A", location_bytes(sequence_id=65535, elevation_deg=0))
        runtime.feed_bytes("A", location_bytes(sequence_id=0, elevation_deg=0))
        snapshot = runtime.tick()
        self.assertEqual(snapshot.anchors["A"].sequence_id, 0)
        self.assertTrue(snapshot.target.valid)
        runtime.close()

    def test_stale_sequence_is_ignored(self) -> None:
        runtime = build_runtime()
        runtime.feed_bytes("A", location_bytes(sequence_id=5))
        runtime.feed_bytes("A", location_bytes(sequence_id=4))
        snapshot = runtime.tick()
        # The view reports the newest raw frame; the cache keeps sequence 5.
        self.assertEqual(snapshot.anchors["A"].sequence_id, 4)
        self.assertEqual(runtime._anchors["A"].target_location.sequence_id, 5)
        self.assertEqual(snapshot.anchors["A"].stats["stale"], 1)
        runtime.close()

    def test_target_loss_after_gap_plans_stop(self) -> None:
        clock = FakeClock(1000.0)
        runtime = build_runtime(clock=clock)
        runtime.feed_bytes("A", location_bytes(distance_cm=250, elevation_deg=0))
        runtime.tick()
        clock.advance(0.4)
        snapshot = runtime.tick()
        self.assertFalse(snapshot.target.valid)
        self.assertEqual((snapshot.planned.vx, snapshot.planned.wz), (0.0, 0.0))
        runtime.close()


class TargetFilteringTest(unittest.TestCase):
    def test_foreign_frame_does_not_poison_sequence_or_cache(self) -> None:
        clock = FakeClock(1000.0)
        runtime = build_runtime(clock=clock)
        runtime.feed_bytes("A", location_bytes(sequence_id=100, distance_cm=250, elevation_deg=0))
        self.assertTrue(runtime.tick().target.valid)

        clock.advance(0.025)
        runtime.feed_bytes(
            "A",
            location_bytes(sequence_id=200, tag_id=0x0000BBB1, distance_cm=50, elevation_deg=0),
        )
        snapshot = runtime.tick()
        self.assertTrue(snapshot.target.valid)
        self.assertAlmostEqual(
            snapshot.target.x or 0.0, 2.5 * math.cos(math.radians(18)), places=6
        )
        self.assertEqual(snapshot.anchors["A"].reject_reason, "foreign_tag")

        clock.advance(0.025)
        runtime.feed_bytes("A", location_bytes(sequence_id=101, distance_cm=250, elevation_deg=0))
        snapshot = runtime.tick()
        self.assertTrue(snapshot.target.valid)
        self.assertEqual(snapshot.anchors["A"].sequence_id, 101)
        self.assertEqual(runtime._anchors["A"].target_location.sequence_id, 101)
        self.assertEqual(snapshot.anchors["A"].stats["stale"], 0)
        runtime.close()

    def test_unknown_version_does_not_replace_the_target(self) -> None:
        runtime = build_runtime()
        runtime.feed_bytes("A", location_bytes(sequence_id=10, distance_cm=250, elevation_deg=0))
        runtime.tick()
        runtime.feed_bytes("A", location_bytes(sequence_id=11, version=0x0200, distance_cm=50, elevation_deg=0))
        snapshot = runtime.tick()
        self.assertTrue(snapshot.target.valid)
        self.assertAlmostEqual(
            snapshot.target.x or 0.0, 2.5 * math.cos(math.radians(18)), places=6
        )
        self.assertEqual(snapshot.anchors["A"].reject_reason, "unknown_version")
        runtime.close()

    def test_mixed_chunk_filters_each_frame(self) -> None:
        runtime = build_runtime()
        chunk = (
            location_bytes(sequence_id=10, distance_cm=250, elevation_deg=0)
            + location_bytes(sequence_id=11, tag_id=0x0000BBB1, distance_cm=50, elevation_deg=0)
            + location_bytes(sequence_id=12, distance_cm=250, elevation_deg=0)
        )
        runtime.feed_bytes("A", chunk)
        snapshot = runtime.tick()
        self.assertTrue(snapshot.target.valid)
        self.assertEqual(runtime._anchors["A"].target_location.sequence_id, 12)
        # The newest raw frame is the accepted one, so the per-frame reject is
        # only visible in the counters.
        self.assertGreaterEqual(snapshot.anchors["A"].stats["rejects"].get("foreign_tag", 0), 1)
        runtime.close()


class RateSemanticsTest(unittest.TestCase):
    def test_receive_rate_and_target_rate_are_distinct(self) -> None:
        clock = FakeClock(1000.0)
        runtime = build_runtime(clock=clock)
        for index in range(4):
            now = clock.now
            runtime.feed_bytes(
                "A", location_bytes(sequence_id=10 + index, distance_cm=250, elevation_deg=0), now
            )
            runtime.feed_bytes(
                "A",
                location_bytes(sequence_id=100 + index, tag_id=0x0000BBB1, distance_cm=50, elevation_deg=0),
                now,
            )
            clock.advance(0.1)
        snapshot = runtime.tick()
        anchor = snapshot.anchors["A"]
        self.assertGreater(anchor.frame_rate_hz, anchor.target_rate_hz)
        self.assertEqual(anchor.frames_in_window, 8)
        self.assertEqual(anchor.target_frames_in_window, 4)
        runtime.close()

    def test_same_instant_burst_does_not_claim_a_high_rate(self) -> None:
        clock = FakeClock(1000.0)
        runtime = build_runtime(clock=clock)
        for index in range(10):
            runtime.feed_bytes(
                "A", location_bytes(sequence_id=10 + index, distance_cm=250, elevation_deg=0), clock.now
            )
        anchor = runtime.tick().anchors["A"]
        self.assertEqual(anchor.frames_in_window, 10)
        self.assertEqual(anchor.frame_rate_hz, 0.0)
        self.assertEqual(anchor.target_rate_hz, 0.0)
        runtime.close()

    def test_rate_drops_to_zero_after_the_stream_stops(self) -> None:
        clock = FakeClock(1000.0)
        runtime = build_runtime(clock=clock)
        for index in range(5):
            runtime.feed_bytes(
                "A", location_bytes(sequence_id=10 + index, distance_cm=250, elevation_deg=0), clock.now
            )
            clock.advance(0.1)
        first = runtime.tick()
        self.assertGreater(first.anchors["A"].target_rate_hz, 0.0)
        clock.advance(1.5)
        later = runtime.tick()
        self.assertEqual(later.anchors["A"].target_rate_hz, 0.0)
        self.assertEqual(later.anchors["A"].frame_rate_hz, 0.0)
        self.assertFalse(later.target.valid)
        runtime.close()


class SessionTest(unittest.TestCase):
    def test_long_gap_requires_consecutive_frames_before_reuse(self) -> None:
        clock = FakeClock(1000.0)
        runtime = build_runtime(clock=clock)
        runtime.feed_bytes("A", location_bytes(sequence_id=10, distance_cm=250, elevation_deg=0))
        self.assertTrue(runtime.tick().target.valid)

        clock.advance(10.0)
        runtime.feed_bytes("A", location_bytes(sequence_id=11, distance_cm=250, elevation_deg=0))
        snapshot = runtime.tick()
        self.assertFalse(snapshot.target.valid)
        self.assertGreater(snapshot.anchors["A"].reacquire_remaining, 0)

        runtime.feed_bytes("A", location_bytes(sequence_id=12, distance_cm=250, elevation_deg=0))
        self.assertFalse(runtime.tick().target.valid)
        runtime.feed_bytes("A", location_bytes(sequence_id=13, distance_cm=250, elevation_deg=0))
        snapshot = runtime.tick()
        self.assertTrue(snapshot.target.valid)
        self.assertEqual(snapshot.anchors["A"].reacquire_remaining, 0)
        runtime.close()

    def test_device_reset_to_zero_is_accepted_after_gap(self) -> None:
        clock = FakeClock(1000.0)
        runtime = build_runtime(clock=clock)
        runtime.feed_bytes("A", location_bytes(sequence_id=5000, distance_cm=250, elevation_deg=0))
        self.assertTrue(runtime.tick().target.valid)
        clock.advance(1.5)
        for sequence in (0, 1, 2):
            runtime.feed_bytes(
                "A", location_bytes(sequence_id=sequence, distance_cm=250, elevation_deg=0)
            )
        snapshot = runtime.tick()
        self.assertTrue(snapshot.target.valid)
        self.assertEqual(snapshot.anchors["A"].sequence_id, 2)
        runtime.close()

    def test_startup_drain_discards_backlog_and_reacquires(self) -> None:
        clock = FakeClock(1000.0)
        source = QueueSource(
            [
                location_bytes(sequence_id=100, distance_cm=50, elevation_deg=0),
                location_bytes(sequence_id=101, distance_cm=50, elevation_deg=0),
            ]
        )
        runtime = build_runtime(
            clock=clock, sources={"A": source, "B": QueueSource()}, drain_on_start=True
        )
        runtime.start()
        try:
            deadline = time.monotonic() + 1.0
            while time.monotonic() < deadline and (
                source.chunks or runtime._anchors["A"].reacquire_remaining == 0
            ):
                time.sleep(0.01)
            runtime.feed_bytes("A", location_bytes(sequence_id=102, distance_cm=250, elevation_deg=0))
            snapshot = runtime.tick()
            self.assertFalse(snapshot.target.valid)
            self.assertGreater(snapshot.anchors["A"].reacquire_remaining, 0)
            runtime.feed_bytes("A", location_bytes(sequence_id=103, distance_cm=250, elevation_deg=0))
            runtime.feed_bytes("A", location_bytes(sequence_id=104, distance_cm=250, elevation_deg=0))
            self.assertTrue(runtime.tick().target.valid)
        finally:
            runtime.close()



    def test_startup_aborts_if_one_port_cannot_open(self) -> None:
        good = QueueSource()
        bad = OpenFailSource()
        runtime = build_runtime(sources={"A": good, "B": bad})
        with self.assertRaises(OSError):
            runtime.start()
        self.assertTrue(good.closed)
        runtime.close()

    def test_startup_refuses_port_held_by_another_process(self) -> None:
        good = PortedQueueSource()
        other = QueueSource()
        runtime = build_runtime(sources={"A": good, "B": other})
        with mock.patch(
            "uwb_follow.runtime.find_processes_using_device",
            return_value=[ProcessRef(pid=123, comm="debug.py")],
        ):
            with self.assertRaises(SerialAccessError) as caught:
                runtime.start()
        self.assertIn("pid 123", str(caught.exception))
        self.assertFalse(good.opened)
        runtime.close()

    def test_one_failed_reader_degrades_the_other_port_keeps_working(self) -> None:
        clock = FakeClock(1000.0)
        source_a = QueueSource([location_bytes(distance_cm=250, elevation_deg=0)])
        source_b = QueueSource(error=OSError("cable unplugged"))
        runtime = build_runtime(clock=clock, sources={"A": source_a, "B": source_b})
        runtime.start()
        try:
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline:
                if (
                    runtime._anchors["B"].stats.snapshot()["reader_error"]
                    and runtime._anchors["A"].target_location is not None
                ):
                    break
                time.sleep(0.01)
            clock.advance(0.05)
            snapshot = runtime.tick()
            self.assertIn("cable unplugged", snapshot.anchors["B"].reader_error or "")
            self.assertTrue(snapshot.target.valid)
            self.assertEqual(snapshot.anchors["A"].reader_error, None)
        finally:
            runtime.close()

    def test_reader_failure_invalidates_cached_observation_immediately(self) -> None:
        clock = FakeClock(1000.0)
        runtime = build_runtime(clock=clock)
        runtime.feed_bytes("A", location_bytes(distance_cm=250, elevation_deg=0))
        snapshot = runtime.tick()
        self.assertTrue(snapshot.target.valid)

        runtime._fail_reader("A", runtime._anchors["A"], OSError("cable unplugged"))
        snapshot = runtime.tick()
        self.assertFalse(snapshot.target.valid)
        self.assertEqual(snapshot.anchors["A"].reject_reason, "reader_failed")
        self.assertFalse(snapshot.anchors["A"].reader_alive)
        self.assertIsNone(snapshot.anchors["A"].data_age_ms)
        self.assertIsNone(runtime._anchors["A"].raw_location)
        self.assertEqual((snapshot.planned.vx, snapshot.planned.wz), (0.0, 0.0))
        runtime.close()

    def test_parse_exception_is_reported_as_reader_failure(self) -> None:
        clock = FakeClock(1000.0)
        source_a = QueueSource([location_bytes(distance_cm=250, elevation_deg=0)])
        runtime = build_runtime(clock=clock, sources={"A": source_a, "B": QueueSource()})
        with mock.patch.object(
            ShadowRuntime, "feed_bytes", side_effect=ValueError("bad frame handler")
        ):
            runtime.start()
            try:
                deadline = time.monotonic() + 1.0
                while time.monotonic() < deadline and runtime._anchors["A"].reader_alive:
                    time.sleep(0.01)
                snapshot = runtime.tick()
                self.assertFalse(snapshot.anchors["A"].reader_alive)
                self.assertIn("bad frame handler", snapshot.anchors["A"].reader_error or "")
                self.assertEqual(snapshot.anchors["A"].reject_reason, "reader_failed")
            finally:
                runtime.close()

    def test_both_readers_dead_ends_the_loop(self) -> None:
        runtime = build_runtime(sources={"A": QueueSource(), "B": QueueSource()})
        runtime.start()
        try:
            runtime._fail_reader("A", runtime._anchors["A"], OSError("gone A"))
            runtime._fail_reader("B", runtime._anchors["B"], OSError("gone B"))
            self.assertEqual(runtime.run_forever(), 4)
        finally:
            runtime.close()

    def test_restart_returns_to_shadow_without_arm_state(self) -> None:
        runtime = build_runtime()
        runtime.feed_bytes("A", location_bytes(distance_cm=250, elevation_deg=0))
        runtime.tick()
        runtime.close()

        restarted = build_runtime()
        snapshot = restarted.tick()
        self.assertFalse(snapshot.target.valid)
        self.assertEqual(snapshot.planned.phase.value, "no_target")
        self.assertFalse(snapshot.planned.motion_output_enabled)
        restarted.close()


class OutputTest(unittest.TestCase):
    def test_health_marker_is_written(self) -> None:
        path = Path(tempfile.mkdtemp()) / "health"
        runtime = build_runtime(health_path=str(path))
        runtime.tick()
        payload = json.loads(path.read_text(encoding="utf-8"))
        self.assertFalse(payload["motion_output_enabled"])
        self.assertIn("phase", payload)
        runtime.close()

    def test_control_log_contains_required_fields(self) -> None:
        logger = null_logger("uwb_follow_log_test")
        capture = CaptureHandler()
        logger.addHandler(capture)
        runtime = build_runtime(logger=logger)
        runtime.feed_bytes("A", location_bytes(distance_cm=250, elevation_deg=0))
        runtime.tick()
        control = next(payload for payload in capture.payloads if payload.get("event") == "control")
        for key in (
            "mode",
            "calibration",
            "phase",
            "target_valid",
            "target_age_ms",
            "no_valid_target_ms",
            "body",
            "target_quality",
            "sources",
            "planned",
            "blocked",
            "motion_output_enabled",
            "anchors",
        ):
            self.assertIn(key, control)
        self.assertFalse(control["motion_output_enabled"])
        self.assertIn("vx", control["planned"])
        self.assertIn("wz", control["planned"])
        anchor = control["anchors"]["A"]
        for key in (
            "port",
            "anchor_id",
            "tag_id",
            "sequence_id",
            "frame_rate_hz",
            "target_rate_hz",
            "frames_in_window",
            "target_frames_in_window",
            "data_age_ms",
            "raw_age_ms",
            "distance_m",
            "azimuth_deg",
            "elevation_deg",
            "tag_status",
            "reader_alive",
            "reacquire_remaining",
            "fix",
        ):
            self.assertIn(key, anchor)
        runtime.close()

    def test_target_lost_is_logged(self) -> None:
        logger = null_logger("uwb_follow_lost_test")
        capture = CaptureHandler()
        logger.addHandler(capture)
        clock = FakeClock(1000.0)
        runtime = build_runtime(clock=clock, logger=logger)
        runtime.feed_bytes("A", location_bytes(distance_cm=250, elevation_deg=0))
        runtime.tick()
        clock.advance(0.4)
        runtime.tick()
        clock.advance(0.6)
        runtime.tick()
        events = [payload.get("event") for payload in capture.payloads]
        self.assertIn("target_lost", events)
        control = [payload for payload in capture.payloads if payload.get("event") == "control"][-1]
        self.assertGreaterEqual(control["no_valid_target_ms"], 300.0)
        runtime.close()


class OccupancyScanTest(unittest.TestCase):
    def test_scan_finds_other_holder(self) -> None:
        proc_root = Path(tempfile.mkdtemp())
        fd_dir = proc_root / "42" / "fd"
        fd_dir.mkdir(parents=True)
        (fd_dir / "3").touch()
        (proc_root / "42" / "comm").write_text("debug.py\n", encoding="utf-8")
        mapping = {str(fd_dir / "3"): "/dev/ttyS1"}
        refs = find_processes_using_device(
            "/dev/ttyS1",
            proc_root=str(proc_root),
            readlink=mapping.__getitem__,
        )
        self.assertEqual(len(refs), 1)
        self.assertEqual(refs[0].pid, 42)
        self.assertEqual(refs[0].comm, "debug.py")

    def test_scan_ignores_unrelated_fd(self) -> None:
        proc_root = Path(tempfile.mkdtemp())
        fd_dir = proc_root / "42" / "fd"
        fd_dir.mkdir(parents=True)
        (fd_dir / "3").touch()
        (proc_root / "42" / "comm").write_text("debug.py\n", encoding="utf-8")
        mapping = {str(fd_dir / "3"): "/dev/ttyS3"}
        refs = find_processes_using_device(
            "/dev/ttyS1",
            proc_root=str(proc_root),
            readlink=mapping.__getitem__,
        )
        self.assertEqual(refs, [])


if __name__ == "__main__":
    unittest.main()
