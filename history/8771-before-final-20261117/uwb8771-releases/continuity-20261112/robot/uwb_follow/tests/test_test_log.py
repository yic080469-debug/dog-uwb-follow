import json
import tempfile
import unittest
from unittest.mock import patch
from pathlib import Path

from m20_follow.test_log import KEEP_RUNS, TestLog, list_logs, read_log


class TestLogCase(unittest.TestCase):
    def test_run_records_commands_feedback_stop_and_post_stop_samples(self):
        with tempfile.TemporaryDirectory() as tmp:
            clock = [100.0]
            log = TestLog(tmp, lambda: clock[0])
            self.assertTrue(log.begin({"controller": "fixture"}))
            sample = {"active": True, "reason": "test_aligning", "requested_axes": {"x": 0, "yaw": -.05},
                      "robot": {"wz": -.1}, "last_wire": {"x": 0, "yaw": -.05}}
            self.assertTrue(log.sample(sample))
            log.stop("operator_disarmed")
            clock[0] = 100.2
            sample.update(active=False, reason="operator_disarmed", requested_axes={"x": 0, "yaw": 0},
                          last_wire={"x": 0, "yaw": 0})
            self.assertTrue(log.sample(sample))
            clock[0] = 101.1
            self.assertTrue(log.sample(sample))
            self.assertIsNone(log.file)
            rows = [json.loads(line) for line in read_log(tmp, log.name).splitlines()]
            self.assertEqual(rows[0]["event"], "start")
            self.assertEqual(rows[-1]["event"], "end")
            self.assertEqual(rows[-1]["reason"], "operator_disarmed")
            self.assertEqual(rows[-2]["last_wire"]["yaw"], 0)
            self.assertTrue(any(row.get("requested_axes", {}).get("yaw") == -.05 for row in rows))
            self.assertEqual(len([row for row in rows if row["event"] == "stop_requested"]), 1)
            self.assertTrue(all("utc" in row and "monotonic" in row for row in rows))
            self.assertEqual(list_logs(tmp)[0]["name"], log.name)

    def test_storage_failure_and_invalid_numeric_data_report_failure(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"occupied"
            path.write_text("file")
            log = TestLog(path)
            self.assertFalse(log.begin({}))
            self.assertIsNotNone(log.error)
            self.assertFalse(log.sample({"active": True, "reason": "following"}))
            log = TestLog(tmp)
            self.assertTrue(log.begin({}))
            self.assertFalse(log.sample({"active": True, "reason": "following", "bad": float("nan")}))
            self.assertIsNone(log.file)

    def test_continuous_logging_rotates_and_preserves_stop_tail(self):
        with tempfile.TemporaryDirectory() as tmp, patch("m20_follow.test_log.MAX_BYTES", 4096):
            clock = [100.0]
            log = TestLog(tmp, lambda: clock[0])
            self.assertTrue(log.begin({"duration_s": None, "controller": "fixture"}))
            first = log.name
            sample = {"active": True, "reason": "test_following", "padding": "x"*500}
            for _ in range(130):
                clock[0] += .11
                self.assertTrue(log.sample(sample))
            self.assertNotEqual(log.name, first)
            self.assertLessEqual(len(list_logs(tmp)), KEEP_RUNS)
            self.assertTrue(all(p.stat().st_size <= 4096 for p in Path(tmp).glob("*.jsonl")))
            rows = [json.loads(line) for line in read_log(tmp, log.name).splitlines()]
            self.assertIn("continued_from", rows[0])
            self.assertIsNone(rows[0]["duration_s"])
            log.stop("operator_disarmed")
            for _ in range(12):
                clock[0] += .11
                self.assertTrue(log.sample({**sample, "active": False, "reason": "operator_disarmed"}))
            self.assertIsNone(log.file)
            rows = [json.loads(line) for line in read_log(tmp, log.name).splitlines()]
            self.assertEqual(rows[-1]["reason"], "operator_disarmed")

    def test_retention_and_download_traversal(self):
        with tempfile.TemporaryDirectory() as tmp:
            log = TestLog(tmp)
            for _ in range(KEEP_RUNS+2):
                self.assertTrue(log.begin({}))
                log.close()
            self.assertEqual(len(list_logs(tmp)), KEEP_RUNS)
            self.assertEqual(len(list(Path(tmp).glob("*.jsonl"))), KEEP_RUNS)
            for name in ("../secret", "%2e%2e%2fsecret", "test-foo.jsonl", "../../test.jsonl"):
                with self.assertRaises(FileNotFoundError):
                    read_log(tmp, name)


if __name__ == "__main__":
    unittest.main()
