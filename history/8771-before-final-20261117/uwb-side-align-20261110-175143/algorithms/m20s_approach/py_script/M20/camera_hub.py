"""RTSP 相机持久化后台读流，避免每次抓图/推理重新建立解码器。"""

import logging
import os
import threading
import time

import cv2


LOGGER = logging.getLogger(__name__)

# FFmpeg 默认会预缓冲多帧，画面会持续落后实时；改用 TCP + 低延迟参数
os.environ.setdefault(
    "OPENCV_FFMPEG_CAPTURE_OPTIONS",
    "rtsp_transport;tcp|fflags;nobuffer|flags;low_delay|max_delay;500000",
)

DEFAULT_MAX_AGE_SEC = 3.0
DEFAULT_CAPTURE_FPS = 20.0
RECONNECT_MAX_BACKOFF_SEC = 8.0


class RtspCameraWorker:
    def __init__(self, name: str, url: str, capture_fps: float = DEFAULT_CAPTURE_FPS):
        self.name = name
        self.url = url
        # 0 表示不节流：始终排空 RTSP 缓冲，保证取到的是最新帧
        self.capture_fps = max(float(capture_fps or 0.0), 0.0)
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._first_frame = threading.Event()
        self._frame = None
        self._frame_ts = 0.0
        self._seq = 0
        self._connected = False
        self._error = ""
        self._thread = threading.Thread(
            target=self._run, name=f"RtspCamera-{name}", daemon=True
        )
        self._thread.start()

    def _open_capture(self):
        # FFmpeg reads the timeout properties at open time; setting them after
        # VideoCapture() leaves a stalled open blocking indefinitely.
        params = []
        for prop_name, value in (
            ("CAP_PROP_OPEN_TIMEOUT_MSEC", 4000),
            ("CAP_PROP_READ_TIMEOUT_MSEC", 4000),
        ):
            prop = getattr(cv2, prop_name, None)
            if prop is not None:
                params.extend([int(prop), value])
        try:
            cap = cv2.VideoCapture(self.url, cv2.CAP_FFMPEG, params)
        except TypeError:
            cap = cv2.VideoCapture(self.url, cv2.CAP_FFMPEG)
        try:
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        except Exception:
            pass
        for prop_name, value in (
            ("CAP_PROP_OPEN_TIMEOUT_MSEC", 4000),
            ("CAP_PROP_READ_TIMEOUT_MSEC", 4000),
        ):
            prop = getattr(cv2, prop_name, None)
            if prop is not None:
                try:
                    cap.set(prop, value)
                except Exception:
                    pass
        if not cap.isOpened():
            cap.release()
            return None
        return cap

    def stop(self):
        self._stop.set()
        self._first_frame.set()
        thread = self._thread
        if thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=6.0)

    def _run(self):
        backoff = 1.0
        min_interval = (1.0 / self.capture_fps) if self.capture_fps > 0 else 0.0
        while not self._stop.is_set():
            cap = self._open_capture()
            if cap is None:
                with self._lock:
                    self._connected = False
                    self._error = "open_failed"
                self._stop.wait(backoff)
                backoff = min(backoff * 2.0, RECONNECT_MAX_BACKOFF_SEC)
                continue

            with self._lock:
                self._connected = True
                self._error = ""
            LOGGER.info("RTSP 相机 [%s] 已连接: %s", self.name, self.url)
            backoff = 1.0

            while not self._stop.is_set():
                started = time.time()
                ok, frame = cap.read()
                if not ok or frame is None:
                    break
                with self._lock:
                    self._frame = frame
                    self._frame_ts = time.time()
                    self._seq += 1
                self._first_frame.set()
                if min_interval > 0:
                    remain = min_interval - (time.time() - started)
                    if remain > 0:
                        self._stop.wait(remain)

            cap.release()
            with self._lock:
                self._connected = False
                self._error = "stream_lost"
            LOGGER.warning("RTSP 相机 [%s] 断流，准备重连", self.name)
            self._stop.wait(1.0)

    def get_frame(self, max_age: float = DEFAULT_MAX_AGE_SEC, wait_sec: float = 0.0):
        if wait_sec > 0 and not self._first_frame.is_set():
            self._first_frame.wait(wait_sec)
        with self._lock:
            if self._frame is None:
                return None
            if time.time() - self._frame_ts > max_age:
                return None
            return self._frame

    def status(self) -> dict:
        with self._lock:
            age = (time.time() - self._frame_ts) * 1000.0 if self._frame_ts else None
            shape = list(self._frame.shape[:2]) if self._frame is not None else None
            return {
                "name": self.name,
                "connected": self._connected,
                "error": self._error,
                "frame_age_ms": round(age, 1) if age is not None else None,
                "frame_seq": self._seq,
                "frame_size": shape,
            }


class CameraHub:
    def __init__(self):
        self._lock = threading.Lock()
        self._workers = {}

    def get_worker(self, name: str, url: str, capture_fps: float = DEFAULT_CAPTURE_FPS):
        stale = None
        with self._lock:
            worker = self._workers.get(name)
            if worker is not None and worker.url == url:
                return worker
            stale = worker
            worker = RtspCameraWorker(name, url, capture_fps)
            self._workers[name] = worker
        if stale is not None:
            stale.stop()
        return worker

    def shutdown(self):
        with self._lock:
            workers = list(self._workers.values())
            self._workers.clear()
        for worker in workers:
            worker.stop()

    def get_frame(
        self,
        name: str,
        url: str,
        max_age: float = DEFAULT_MAX_AGE_SEC,
        wait_sec: float = 0.0,
        capture_fps: float = DEFAULT_CAPTURE_FPS,
    ):
        if not url:
            return None
        return self.get_worker(name, url, capture_fps).get_frame(max_age, wait_sec)

    def status(self, name: str):
        with self._lock:
            worker = self._workers.get(name)
        return worker.status() if worker else None


CAMERA_HUB = CameraHub()
