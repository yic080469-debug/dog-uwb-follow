"""Liveness marker for the container health check.

The marker reflects the receive/control loop, not whether a tag is present.
A tag going offline must not make Docker restart the container.

The age is carried by ``time.monotonic()`` so a wall-clock jump cannot make a
stuck loop look fresh.  The wall timestamp is kept only for humans.
"""

from __future__ import annotations

import json
import logging
import os
import time
import uuid
from pathlib import Path
from typing import Any

from .logging_setup import log_event


class HealthWriter:
    def __init__(self, path: str | Path, *, logger: logging.Logger | None = None):
        self._path = Path(path)
        self._logger = logger
        self._session = uuid.uuid4().hex
        self._warn_interval_s = 60.0
        self._last_warn_at: float | None = None
        self.last_error: str | None = None

    @property
    def session(self) -> str:
        return self._session

    def update(self, **fields: Any) -> None:
        payload = {
            "version": 1,
            "session": self._session,
            "pid": os.getpid(),
            "monotonic": time.monotonic(),
            "wall_time": time.time(),
        }
        payload.update(fields)
        try:
            self._path.parent.mkdir(parents=True, exist_ok=True)
            temp = self._path.with_name(self._path.name + ".tmp")
            temp.write_text(json.dumps(payload, ensure_ascii=False, allow_nan=False), encoding="utf-8")
            os.replace(temp, self._path)
            self.last_error = None
        except (OSError, TypeError, ValueError) as exc:
            self.last_error = str(exc)
            now = time.monotonic()
            if (
                self._logger is not None
                and (self._last_warn_at is None or now - self._last_warn_at >= self._warn_interval_s)
            ):
                self._last_warn_at = now
                log_event(
                    self._logger,
                    logging.WARNING,
                    "health_marker_unwritable",
                    path=str(self._path),
                    error=str(exc),
                )
