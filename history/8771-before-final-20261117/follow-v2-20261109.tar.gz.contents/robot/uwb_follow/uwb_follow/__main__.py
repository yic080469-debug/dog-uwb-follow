"""Entry point for the indoor shadow runtime."""

from __future__ import annotations

import argparse
import json
import logging
import os
import signal
import sys
from pathlib import Path

from .config import ConfigError, config_summary, load_config
from .logging_setup import configure_logger, log_event
from .runtime import ShadowRuntime
from .serialport import SerialAccessError


def _default_config_path() -> Path:
    override = os.environ.get("UWB_FOLLOW_CONFIG")
    if override:
        return Path(override)
    return Path(__file__).resolve().parent.parent / "config.json"


def preflight_problems(config, config_path: str, log_dir: str | None) -> list[str]:
    """Check the final runtime identity can actually read/write what it needs."""
    problems: list[str] = []
    if not os.access(config_path, os.R_OK):
        problems.append(f"config is not readable: {config_path}")
    for anchor in config.anchors:
        port = anchor.serial_port
        if not os.path.exists(port):
            problems.append(f"{anchor.name}: serial device does not exist: {port}")
        elif not os.access(port, os.R_OK):
            problems.append(f"{anchor.name}: serial device is not readable: {port}")
    if log_dir:
        directory = Path(log_dir)
        try:
            directory.mkdir(parents=True, exist_ok=True)
            probe = directory / ".write-probe"
            probe.write_text("ok", encoding="utf-8")
            probe.unlink()
        except OSError as exc:
            problems.append(f"log directory is not writable: {log_dir}: {exc}")
    return problems


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="M20S UWB shadow follower (no motion output)")
    parser.add_argument("--config", default=str(_default_config_path()))
    parser.add_argument("--check-config", action="store_true", help="validate config and exit")
    parser.add_argument("--duration", type=float, default=None, help="stop after N seconds (acceptance runs)")
    args = parser.parse_args(argv)

    try:
        config = load_config(args.config)
    except ConfigError as exc:
        print(f"config error: {exc}", file=sys.stderr)
        return 2

    if args.check_config:
        print(json.dumps(config_summary(config), ensure_ascii=False, indent=2))
        return 0

    log_dir = os.environ.get("UWB_FOLLOW_LOG_DIR", config.logging.directory)
    problems = preflight_problems(config, args.config, log_dir)
    if problems:
        print(
            json.dumps(
                {"event": "preflight_failed", "problems": problems, "motion_output_enabled": False},
                ensure_ascii=False,
            ),
            file=sys.stderr,
        )
        return 3

    logger = configure_logger(
        "uwb_follow",
        level=config.logging.level,
        directory=log_dir,
        max_bytes=config.logging.max_bytes,
        backup_count=config.logging.backup_count,
    )
    runtime = ShadowRuntime(config, logger=logger)

    def _request_stop(signum, frame) -> None:
        log_event(logger, logging.INFO, "signal_received", signum=signum)
        runtime.request_stop()

    for name in ("SIGINT", "SIGTERM"):
        if hasattr(signal, name):
            try:
                signal.signal(getattr(signal, name), _request_stop)
            except (OSError, ValueError):
                pass

    try:
        runtime.start()
    except (SerialAccessError, OSError, ValueError) as exc:
        log_event(logger, logging.ERROR, "startup_failed", error=str(exc), motion_output_enabled=False)
        runtime.close()
        return 3

    try:
        return runtime.run_forever(max_seconds=args.duration)
    except Exception as exc:  # noqa: BLE001 - never leave the container silent
        log_event(logger, logging.CRITICAL, "runtime_crashed", error=str(exc), motion_output_enabled=False)
        return 1
    finally:
        runtime.close()


if __name__ == "__main__":
    raise SystemExit(main())
