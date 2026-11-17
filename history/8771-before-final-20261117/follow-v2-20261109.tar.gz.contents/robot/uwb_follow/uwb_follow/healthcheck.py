"""Docker HEALTHCHECK entry point.

Exit code 0 means the receive/control loop refreshed the marker recently and
at least one reader is alive.  A missing tag is deliberately not part of this
decision.  One dead reader is reported as ``degraded`` (the other port keeps
running); both dead, a stale marker or a malformed marker is ``unhealthy``.
"""

from __future__ import annotations

import argparse
import json
import math
import time
from pathlib import Path

HEALTHY = "healthy"
DEGRADED = "degraded"
UNHEALTHY = "unhealthy"


def check(
    path: str | Path,
    max_age_s: float,
    *,
    now_monotonic: float | None = None,
) -> tuple[bool, str, str]:
    marker = Path(path)
    try:
        raw = marker.read_text(encoding="utf-8")
    except OSError:
        return False, UNHEALTHY, "health marker missing or unreadable"
    try:
        payload = json.loads(raw)
    except json.JSONDecodeError:
        return False, UNHEALTHY, "health marker is not valid JSON"
    if not isinstance(payload, dict):
        return False, UNHEALTHY, "health marker is not an object"
    if not isinstance(payload.get("session"), str) or not payload["session"]:
        return False, UNHEALTHY, "health marker has no session"
    moment = payload.get("monotonic")
    if isinstance(moment, bool) or not isinstance(moment, (int, float)) or not math.isfinite(moment):
        return False, UNHEALTHY, "health marker has no monotonic timestamp"

    now = time.monotonic() if now_monotonic is None else now_monotonic
    age = now - float(moment)
    if age < -0.5:
        return False, UNHEALTHY, f"health marker is from the future ({age:.1f}s)"
    if age > max_age_s:
        return False, UNHEALTHY, f"health marker is {age:.1f}s old (limit {max_age_s:.1f}s)"

    ports = payload.get("ports")
    if ports is None:
        return False, UNHEALTHY, "health marker has no reader status"
    if not isinstance(ports, dict) or not ports:
        return False, UNHEALTHY, "health marker reader status is malformed"
    alive = [name for name, entry in ports.items() if isinstance(entry, dict) and entry.get("reader_alive")]
    if not alive:
        return False, UNHEALTHY, "no serial reader is alive"
    if len(alive) < len(ports):
        return True, DEGRADED, f"readers alive: {', '.join(sorted(alive))}; age {age:.1f}s"
    return True, HEALTHY, f"readers alive: {', '.join(sorted(alive))}; age {age:.1f}s"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="uwb-follow liveness check")
    parser.add_argument("path", nargs="?", default="/tmp/uwb-follow/health")
    parser.add_argument("--max-age", type=float, default=5.0)
    args = parser.parse_args(argv)
    healthy, status, detail = check(args.path, args.max_age)
    print(json.dumps({"healthy": healthy, "status": status, "detail": detail}, ensure_ascii=False))
    return 0 if healthy else 1


if __name__ == "__main__":
    raise SystemExit(main())
