from __future__ import annotations

import json
import logging
import tempfile
import time
import unittest
from pathlib import Path

from uwb_follow.health import HealthWriter
from uwb_follow.healthcheck import DEGRADED, HEALTHY, UNHEALTHY, check
from uwb_follow.logging_setup import null_logger


class CaptureHandler(logging.Handler):
    def __init__(self) -> None:
        super().__init__()
        self.payloads: list[dict] = []

    def emit(self, record: logging.LogRecord) -> None:
        if isinstance(record.msg, dict):
            self.payloads.append(dict(record.msg))


def write_marker(directory: Path, **fields) -> Path:
    payload = {
        "version": 1,
        "session": "session-test",
        "pid": 1,
        "monotonic": time.monotonic(),
        "wall_time": time.time(),
        "ports": {
            "A": {"reader_alive": True, "reader_error": None},
            "B": {"reader_alive": True, "reader_error": None},
        },
    }
    payload.update(fields)
    path = directory / "health"
    path.write_text(json.dumps(payload), encoding="utf-8")
    return path


class HealthCheckTest(unittest.TestCase):
    def test_fresh_marker_with_two_readers_is_healthy(self) -> None:
        path = write_marker(Path(tempfile.mkdtemp()))
        healthy, status, detail = check(path, 5.0)
        self.assertTrue(healthy)
        self.assertEqual(status, HEALTHY)
        self.assertIn("A", detail)

    def test_wall_clock_rollback_does_not_affect_freshness(self) -> None:
        path = write_marker(Path(tempfile.mkdtemp()), wall_time=time.time() - 3600.0)
        healthy, status, _detail = check(path, 5.0)
        self.assertTrue(healthy)
        self.assertEqual(status, HEALTHY)

    def test_stale_marker_is_unhealthy(self) -> None:
        path = write_marker(Path(tempfile.mkdtemp()), monotonic=time.monotonic() - 30.0)
        healthy, status, detail = check(path, 5.0)
        self.assertFalse(healthy)
        self.assertEqual(status, UNHEALTHY)
        self.assertIn("old", detail)

    def test_future_marker_is_unhealthy(self) -> None:
        path = write_marker(Path(tempfile.mkdtemp()), monotonic=time.monotonic() + 60.0)
        healthy, status, _detail = check(path, 5.0)
        self.assertFalse(healthy)
        self.assertEqual(status, UNHEALTHY)

    def test_missing_marker_is_unhealthy(self) -> None:
        healthy, status, _detail = check(Path(tempfile.mkdtemp()) / "health", 5.0)
        self.assertFalse(healthy)
        self.assertEqual(status, UNHEALTHY)

    def test_corrupt_or_incomplete_marker_is_unhealthy(self) -> None:
        path = Path(tempfile.mkdtemp()) / "health"
        path.write_text("{not json", encoding="utf-8")
        self.assertFalse(check(path, 5.0)[0])

        path.write_text(json.dumps({"monotonic": time.monotonic()}), encoding="utf-8")
        self.assertFalse(check(path, 5.0)[0])

        path.write_text(
            json.dumps({"session": "s", "monotonic": time.monotonic()}), encoding="utf-8"
        )
        self.assertFalse(check(path, 5.0)[0])

    def test_single_dead_reader_is_degraded_but_not_unhealthy(self) -> None:
        path = write_marker(
            Path(tempfile.mkdtemp()),
            ports={
                "A": {"reader_alive": True},
                "B": {"reader_alive": False, "reader_error": "cable unplugged"},
            },
        )
        healthy, status, detail = check(path, 5.0)
        self.assertTrue(healthy)
        self.assertEqual(status, DEGRADED)
        self.assertIn("A", detail)

    def test_all_readers_dead_is_unhealthy(self) -> None:
        path = write_marker(
            Path(tempfile.mkdtemp()),
            ports={"A": {"reader_alive": False}, "B": {"reader_alive": False}},
        )
        healthy, status, _detail = check(path, 5.0)
        self.assertFalse(healthy)
        self.assertEqual(status, UNHEALTHY)


class HealthWriterTest(unittest.TestCase):
    def test_writer_produces_a_readable_marker(self) -> None:
        directory = Path(tempfile.mkdtemp())
        writer = HealthWriter(directory / "health")
        writer.update(phase="hold", motion_output_enabled=False, ports={"A": {"reader_alive": True}})
        payload = json.loads((directory / "health").read_text(encoding="utf-8"))
        self.assertEqual(payload["session"], writer.session)
        self.assertLess(abs(payload["monotonic"] - time.monotonic()), 1.0)
        self.assertFalse(payload["motion_output_enabled"])

    def test_writer_sessions_differ(self) -> None:
        directory = Path(tempfile.mkdtemp())
        first = HealthWriter(directory / "a")
        second = HealthWriter(directory / "b")
        self.assertNotEqual(first.session, second.session)

    def test_write_failure_warns_with_a_rate_limit_and_keeps_trying(self) -> None:
        blocker = Path(tempfile.mkdtemp()) / "not-a-directory"
        blocker.write_text("x", encoding="utf-8")
        logger = null_logger("uwb_health_writer_test")
        capture = CaptureHandler()
        logger.addHandler(capture)
        writer = HealthWriter(blocker / "health", logger=logger)
        writer.update()
        writer.update()
        self.assertIsNotNone(writer.last_error)
        events = [payload for payload in capture.payloads if payload.get("event") == "health_marker_unwritable"]
        self.assertEqual(len(events), 1)


if __name__ == "__main__":
    unittest.main()
