"""线程安全的运行时可观测状态，供调试台实时展示闭环中间过程。"""

import copy
import threading
import time
from collections import deque


def _fmt_time(ts: float) -> str:
    return time.strftime("%H:%M:%S", time.localtime(ts))


class RuntimeState:
    def __init__(self, max_events: int = 200, max_history: int = 300):
        self._lock = threading.RLock()
        self._events = deque(maxlen=max_events)
        self._history = deque(maxlen=max_history)
        self._status = {"code": "0", "desc": "", "task_id": None, "updated_at": 0.0}
        self._vision = self._empty_vision()
        self._scan = {
            "camera": None,
            "index": 0,
            "total": 0,
            "hit": None,
            "detect_ms": None,
            "updated_at": 0.0,
        }
        self._action = {
            "name": None,
            "label": "",
            "start_ts": 0.0,
            "duration_s": 0.0,
            "active": False,
            "progress": 0.0,
        }
        self._work = {
            "task_type": None,
            "target_visible": False,
            "lost_sec": 0.0,
            "lost_timeout": 0.0,
            "loop_ms": None,
            "frame_wait_ms": None,
            "ai_ms": None,
            "updated_at": 0.0,
        }
        self._last_visible = None

    @staticmethod
    def _empty_vision() -> dict:
        return {
            "visible": False,
            "source": None,
            "bbox": None,
            "distance_m": None,
            "distance_target_m": None,
            "distance_source": None,
            "yaw_error_deg": None,
            "pixel_dx": None,
            "confidence": None,
            "infer_ms": None,
            "frame_age_ms": None,
            "color_size": None,
            "depth_size": None,
            "color_bbox": None,
            "depth_roi": None,
            "depth_roi_inside": None,
            "depth_valid_ratio": None,
            "depth_spread_m": None,
            "depth_distance_m": None,
            "distance_bbox_estimate_m": None,
            "quality_ok": None,
            "quality_reason": None,
            "confirm_frames": 0,
            "confirm_required": 0,
            "success_blocked_reason": None,
            "updated_at": 0.0,
        }

    def reset_for_task(self, task_id, expect_distance_m=None):
        with self._lock:
            self._vision = self._empty_vision()
            if expect_distance_m is not None:
                self._vision["distance_target_m"] = round(float(expect_distance_m), 3)
            self._scan = {
                "camera": None,
                "index": 0,
                "total": 0,
                "hit": None,
                "detect_ms": None,
                "updated_at": 0.0,
            }
            self._action = {
                "name": None,
                "label": "",
                "start_ts": 0.0,
                "duration_s": 0.0,
                "active": False,
                "progress": 0.0,
            }
            self._work.update({
                "target_visible": False,
                "lost_sec": 0.0,
                "lost_timeout": 0.0,
                "loop_ms": None,
                "frame_wait_ms": None,
                "ai_ms": None,
                "updated_at": time.time(),
            })
            self._history.clear()
            self._last_visible = None
            self.note_event(f"任务 {task_id} 启动", level="task")

    def note_status(self, code, desc=None, task_id=None):
        code = str(code)
        now = time.time()
        with self._lock:
            changed = (
                code != self._status["code"]
                or (desc is not None and desc != self._status["desc"])
                or (task_id is not None and task_id != self._status["task_id"])
            )
            self._status = {
                "code": code,
                "desc": desc if desc is not None else self._status["desc"],
                "task_id": task_id if task_id is not None else self._status["task_id"],
                "updated_at": now,
            }
            if changed:
                label = f"状态切换 -> {code}"
                if desc:
                    label += f" ({desc})"
                self.note_event(label, level="status")

    def update_vision(self, **kwargs):
        now = time.time()
        with self._lock:
            if "updated_at" not in kwargs:
                kwargs["updated_at"] = now
            self._vision.update(kwargs)
            visible = bool(self._vision.get("visible"))
            if visible:
                self._history.append({
                    "t": now,
                    "distance": self._vision.get("distance_m"),
                    "yaw": self._vision.get("yaw_error_deg"),
                    "target": self._vision.get("distance_target_m"),
                    "visible": True,
                })
                if self._last_visible is not True:
                    self.note_event(
                        f"目标重新锁定: 距离 {self._vision.get('distance_m')} m, "
                        f"偏航 {self._vision.get('yaw_error_deg')}°",
                        level="target",
                    )
            elif self._last_visible is True:
                self._history.append({
                    "t": now,
                    "distance": None,
                    "yaw": None,
                    "target": self._vision.get("distance_target_m"),
                    "visible": False,
                })
                reason = self._vision.get("lost_reason") or "目标丢失"
                self.note_event(reason, level="warning")
            self._last_visible = visible

    def mark_vision_lost(self, reason: str):
        now = time.time()
        with self._lock:
            was_visible = self._last_visible is True
            self._vision.update({
                "visible": False,
                "lost_reason": reason,
                "updated_at": now,
            })
            if was_visible:
                self._history.append({
                    "t": now,
                    "distance": None,
                    "yaw": None,
                    "target": self._vision.get("distance_target_m"),
                    "visible": False,
                })
                self.note_event(reason, level="warning")
            self._last_visible = False

    def update_scan(self, camera=None, index=None, total=None, hit=None, detect_ms=None):
        with self._lock:
            self._scan.update({
                "camera": camera if camera is not None else self._scan["camera"],
                "index": index if index is not None else self._scan["index"],
                "total": total if total is not None else self._scan["total"],
                "hit": hit if hit is not None else self._scan["hit"],
                "detect_ms": detect_ms if detect_ms is not None else self._scan["detect_ms"],
                "updated_at": time.time(),
            })

    def begin_action(self, name: str, label: str, duration_s: float):
        now = time.time()
        with self._lock:
            self._action = {
                "name": name,
                "label": label,
                "start_ts": now,
                "duration_s": max(float(duration_s), 0.0),
                "active": True,
                "progress": 0.0,
            }
            self.note_event(label, level="action")

    def end_action(self, name=None):
        with self._lock:
            if name and self._action.get("name") != name:
                return
            if not self._action.get("active"):
                return
            self._action.update({
                "active": False,
                "progress": 1.0,
                "end_ts": time.time(),
            })

    def update_work(self, **kwargs):
        with self._lock:
            self._work.update(kwargs)
            self._work["updated_at"] = time.time()

    def note_event(self, msg: str, level: str = "info"):
        now = time.time()
        with self._lock:
            self._events.append({
                "t": now,
                "time": _fmt_time(now),
                "level": level,
                "msg": str(msg),
            })

    def clear_events(self):
        with self._lock:
            self._events.clear()

    def snapshot(self, include_history: bool = True) -> dict:
        now = time.time()
        with self._lock:
            action = copy.deepcopy(self._action)
            if action.get("active") and action.get("duration_s", 0) > 0:
                elapsed = now - action["start_ts"]
                action["progress"] = round(min(max(elapsed / action["duration_s"], 0.0), 1.0), 3)
                action["elapsed_s"] = round(elapsed, 2)
            data = {
                "now": now,
                "status": copy.deepcopy(self._status),
                "vision": copy.deepcopy(self._vision),
                "scan": copy.deepcopy(self._scan),
                "action": action,
                "work": copy.deepcopy(self._work),
                "events": list(reversed(self._events)),
            }
            if include_history:
                data["history"] = list(self._history)
            return data

    def overlay_snapshot(self) -> dict:
        now = time.time()
        with self._lock:
            action = copy.deepcopy(self._action)
            if action.get("active") and action.get("duration_s", 0) > 0:
                action["progress"] = round(
                    min(max((now - action["start_ts"]) / action["duration_s"], 0.0), 1.0), 3
                )
            return {
                "now": now,
                "status": copy.deepcopy(self._status),
                "vision": copy.deepcopy(self._vision),
                "scan": copy.deepcopy(self._scan),
                "action": action,
                "work": copy.deepcopy(self._work),
            }


RUNTIME_STATE = RuntimeState()
