"""Persistent selection for the existing normalized-axis follow controller."""
import json
import os
from pathlib import Path

MODES = {"assist": 2, "normal": 0}


class FollowMode:
    def __init__(self, path):
        self.path = Path(path)
        self.name = "assist"
        try:
            name = json.loads(self.path.read_text(encoding="utf-8"))["mode"]
        except FileNotFoundError:
            return
        if name not in MODES:
            raise ValueError("invalid saved follow mode")
        self.name = name

    @property
    def value(self):
        return MODES[self.name]

    def save(self, name):
        if name not in MODES:
            raise ValueError("invalid follow mode")
        self.path.parent.mkdir(parents=True, exist_ok=True)
        temp = self.path.with_suffix(".tmp")
        try:
            with temp.open("w", encoding="utf-8") as f:
                json.dump({"mode": name}, f)
                f.flush()
                os.fsync(f.fileno())
            os.replace(temp, self.path)
        finally:
            if temp.exists():
                temp.unlink()
        self.name = name

    def status(self, actual_mode):
        return {"selected": self.name, "requested_mode": self.value,
                "actual_mode": actual_mode, "confirmed": actual_mode == self.value,
                "obstacle_avoidance": "factory_assist" if self.value == 2 else "none"}
