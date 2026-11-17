"""Per-run JSONL commissioning records, bounded retention and safe downloads."""
import json
import os
import re
import threading
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path

NAME = re.compile(r"test-[0-9]{8}T[0-9]{12}Z-[0-9a-f]{8}\.jsonl\Z")
MAX_BYTES = 5 * 1024 * 1024
KEEP_RUNS = 20


def default_directory():
    return os.environ.get("UWB_TEST_LOG_DIR", "/tmp/uwb-follow-test-logs")


def list_logs(directory):
    root = Path(directory)
    if not root.exists():
        return []
    result = []
    for p in root.iterdir():
        if NAME.fullmatch(p.name) and not p.is_symlink() and p.is_file():
            stat = p.stat()
            result.append({"name": p.name, "bytes": stat.st_size, "modified_unix": stat.st_mtime,
                           "download": "/api/test/logs/"+p.name})
    return sorted(result, key=lambda row: row["name"], reverse=True)[:KEEP_RUNS]


def read_log(directory, name):
    if not NAME.fullmatch(name):
        raise FileNotFoundError("invalid_log_name")
    root = Path(directory).resolve()
    p = root/name
    if p.is_symlink() or p.resolve().parent != root:
        raise FileNotFoundError("invalid_log_path")
    with p.open("rb") as f:
        content = f.read(MAX_BYTES+1)
    if len(content) > MAX_BYTES:
        raise ValueError("log_size_limit")
    return content


class TestLog:
    def __init__(self, directory=None, clock=time.monotonic):
        self.directory = Path(default_directory() if directory is None else directory)
        self.clock = clock
        self.lock = threading.Lock()
        self.file = None
        self.name = None
        self.error = None
        self.bytes = 0
        self.next_sample = 0
        self.close_at = None
        self.metadata = {}

    def _write(self, kind, **data):
        row = {"event": kind, "utc": datetime.now(timezone.utc).isoformat(),
               "monotonic": self.clock(), **data}
        line = json.dumps(row, ensure_ascii=False, allow_nan=False)+"\n"
        size = len(line.encode("utf-8"))
        if self.bytes+size > MAX_BYTES:
            raise OSError("test_log_size_limit")
        self.file.write(line)
        self.file.flush()
        self.bytes += size

    def _fail(self, exc):
        self.error = type(exc).__name__+": "+str(exc)
        if self.file:
            try:
                self.file.close()
            except OSError:
                pass
        self.file = None

    def _open_segment(self, previous=None):
        self.directory.mkdir(parents=True, exist_ok=True)
        self.name = "test-"+datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")+"-"+uuid.uuid4().hex[:8]+".jsonl"
        self.file = (self.directory/self.name).open("x", encoding="utf-8", newline="\n")
        self.bytes, self.next_sample = 0, 0
        self._write("start", schema=1, sample_interval_s=.1,
                    **self.metadata, **({"continued_from": previous} if previous else {}))
        entries = sorted((p for p in self.directory.iterdir()
                          if NAME.fullmatch(p.name) and not p.is_symlink() and p.is_file()),
                         key=lambda p: p.name, reverse=True)
        for p in entries[KEEP_RUNS:]:
            p.unlink()

    def begin(self, metadata):
        with self.lock:
            try:
                self._finish("next_test")
                self.metadata = dict(metadata)
                self.close_at = None
                self._open_segment()
                self.error = None
                return True
            except (OSError, ValueError, TypeError) as exc:
                self._fail(exc)
                return False

    def stop(self, reason):
        with self.lock:
            if self.file and self.close_at is None:
                try:
                    self._write("stop_requested", reason=reason)
                    self.close_at = self.clock()+1
                except (OSError, ValueError, TypeError) as exc:
                    self._fail(exc)

    def sample(self, data):
        with self.lock:
            if not self.file:
                return self.error is None
            try:
                now = self.clock()
                if now >= self.next_sample:
                    # Reserve space for stop/end records; rotate without ending control.
                    size = len(json.dumps(data, ensure_ascii=False, allow_nan=False).encode("utf-8"))+256
                    if self.bytes+size+1024 > MAX_BYTES:
                        previous = self.name
                        self._finish("log_rotation")
                        self._open_segment(previous)
                    self._write("sample", **data)
                    self.next_sample = now+.1
                if not data["active"] and self.close_at is None:
                    self._write("stop_requested", reason=data["reason"])
                    self.close_at = now+1
                if self.close_at is not None and now >= self.close_at:
                    self._finish(data["reason"])
                return True
            except (OSError, ValueError, TypeError) as exc:
                self._fail(exc)
                return False

    def _finish(self, reason):
        if self.file:
            self._write("end", reason=reason)
            os.fsync(self.file.fileno())
            self.file.close()
            self.file = None

    def close(self, reason="shutdown"):
        with self.lock:
            try:
                self._finish(reason)
            except (OSError, ValueError, TypeError) as exc:
                self._fail(exc)
