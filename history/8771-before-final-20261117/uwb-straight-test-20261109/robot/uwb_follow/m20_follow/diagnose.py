"""Observe official telemetry on a persistent connection, without motion writes."""
import argparse
import json
import time
from .settings import load_settings
from .transport import M20Session


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--execution", default="execution.json")
    parser.add_argument("--ports", required=True)
    parser.add_argument("--duration", type=float, default=30.0)
    args = parser.parse_args()
    settings = load_settings(args.execution, args.ports)
    session = M20Session(settings.host, settings.port, enabled=False, settings=settings)
    session.start()
    begin, previous = time.monotonic(), None
    try:
        while time.monotonic()-begin < args.duration:
            now, state = time.monotonic(), session.state()
            current = (state.connected, state.mode, state.motion, state.gait, state.hes, state.ooa, state.error)
            if current != previous:
                print(json.dumps({"elapsed_s": round(now-begin, 3), "state": current,
                                  "ready": state.ready(now, native=settings.native), "fault_epoch": state.fault_epoch}), flush=True)
                previous = current
            time.sleep(0.05)
    finally:
        session.close()


if __name__ == "__main__":
    main()
