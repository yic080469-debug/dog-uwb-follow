"""Structured JSON logging with size-bounded rotation."""

from __future__ import annotations

import json
import logging
import sys
from datetime import datetime, timezone
from logging.handlers import RotatingFileHandler
from pathlib import Path
from typing import Any


class JsonLineFormatter(logging.Formatter):
    def format(self, record: logging.LogRecord) -> str:
        if isinstance(record.msg, dict):
            payload = dict(record.msg)
        else:
            payload = {"message": record.getMessage()}
        payload.setdefault("ts", datetime.now(timezone.utc).isoformat(timespec="milliseconds"))
        payload.setdefault("level", record.levelname)
        if record.exc_info and "exc" not in payload:
            payload["exc"] = self.formatException(record.exc_info)
        try:
            return json.dumps(payload, ensure_ascii=False, allow_nan=False, default=str)
        except (TypeError, ValueError):
            return json.dumps(
                {"ts": payload.get("ts"), "level": payload.get("level"), "message": str(payload)},
                ensure_ascii=False,
            )


def log_event(logger: logging.Logger, level: int, event: str, **fields: Any) -> None:
    payload = {"event": event}
    payload.update(fields)
    logger.log(level, payload)


def _level(name: str) -> int:
    return getattr(logging, name.upper(), logging.INFO)


def configure_logger(
    name: str,
    *,
    level: str = "INFO",
    directory: str | None = None,
    max_bytes: int = 10 * 1024 * 1024,
    backup_count: int = 3,
    console: bool = True,
) -> logging.Logger:
    logger = logging.getLogger(name)
    logger.setLevel(_level(level))
    logger.propagate = False
    for handler in list(logger.handlers):
        logger.removeHandler(handler)
        handler.close()

    formatter = JsonLineFormatter()
    if console:
        stream = logging.StreamHandler(sys.stdout)
        stream.setFormatter(formatter)
        logger.addHandler(stream)

    if directory:
        try:
            log_dir = Path(directory)
            log_dir.mkdir(parents=True, exist_ok=True)
            file_handler = RotatingFileHandler(
                log_dir / "uwb-follow.jsonl",
                maxBytes=max_bytes,
                backupCount=backup_count,
                encoding="utf-8",
            )
            file_handler.setFormatter(formatter)
            logger.addHandler(file_handler)
        except OSError as exc:
            logger.warning({"event": "log_file_unavailable", "directory": directory, "error": str(exc)})

    if not logger.handlers:
        logger.addHandler(logging.NullHandler())
    return logger


def null_logger(name: str = "uwb_follow_test") -> logging.Logger:
    logger = logging.getLogger(name)
    logger.handlers.clear()
    logger.addHandler(logging.NullHandler())
    logger.setLevel(logging.DEBUG)
    logger.propagate = False
    return logger
