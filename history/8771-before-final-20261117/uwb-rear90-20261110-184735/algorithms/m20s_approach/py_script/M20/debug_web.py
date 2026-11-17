"""
M20S 目标逼近现场调试控制台 (Web Debugger)

- 全链路体检：TTL 缓存 + 线程池并行探测，避免拖慢主服务
- 实时过程数据：/api/debug/live 返回状态机、视觉闭环、底盘动作、事件流
- 服务端标注 MJPEG：/api/debug/live.mjpg 在视频上实时叠加距离/偏航/耗时信息
- 单帧抓图、单帧 AI 检测、增量日志、异步底盘微调
"""

import base64
import logging
import socket
import threading
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor

import cv2
import flask
import numpy as np
import requests

from camera_hub import CAMERA_HUB
from detector_client import InternalDetectorClient
from hud_text import draw_text, text_size
from runtime_state import RUNTIME_STATE
from task_status import get_status_meta


# ===================== 日志环形缓冲（增量拉取） =====================
LOG_BUFFER = deque(maxlen=400)
_LOG_LOCK = threading.Lock()
_LOG_SEQ = 0


class InMemoryLogHandler(logging.Handler):
    def emit(self, record):
        global _LOG_SEQ
        try:
            message = record.getMessage()
            if record.exc_info:
                message += " | " + logging.Formatter().formatException(record.exc_info)
            with _LOG_LOCK:
                _LOG_SEQ += 1
                LOG_BUFFER.append({
                    "seq": _LOG_SEQ,
                    "time": time.strftime("%H:%M:%S", time.localtime(record.created)),
                    "level": record.levelname,
                    "logger": record.name,
                    "msg": message,
                })
        except Exception:
            pass


_LOG_HANDLER = InMemoryLogHandler()
_LOG_HANDLER.setLevel(logging.INFO)
if not any(isinstance(h, InMemoryLogHandler) for h in logging.getLogger().handlers):
    logging.getLogger().addHandler(_LOG_HANDLER)

# 实时轮询会高频请求 Flask，访问日志对现场排障无价值，关闭以避免刷屏
logging.getLogger("werkzeug").setLevel(logging.WARNING)


# ===================== 全链路探测（共享线程池 + TTL 缓存） =====================
_OVERVIEW_CACHE = {"ts": 0.0, "data": None}
_OVERVIEW_LOCK = threading.Lock()
_OVERVIEW_REFRESH_LOCK = threading.Lock()
_PROBE_POOL = ThreadPoolExecutor(max_workers=8, thread_name_prefix="debug-probe")


# ===================== 手动微调状态 =====================
_JOG_LOCK = threading.Lock()
_JOG_STATE = {
    "busy": False,
    "action": None,
    "started_at": 0.0,
    "finished_at": 0.0,
    "message": "",
}

_ACTION_NAMES = {
    "stand": "站立",
    "lie_down": "趴下",
    "mode_assist": "切换辅助模式",
    "mode_regular": "切换常规模式",
    "turn": "旋转",
    "move": "直线位移",
    "cancel": "急停取消",
}


_STATUS_HUD = {
    "-1": "线程停止",
    "0": "待机",
    "1": "全局搜寻",
    "2": "全局锁定",
    "3": "全局中止",
    "4": "局部搜寻",
    "5": "局部逼近",
    "6": "逼近成功",
    "7": "逼近超时",
    "8": "逼近中止",
}

_CAM_LABEL_CN = {"rgbd": "深度", "front": "前视", "left": "左视", "right": "右视"}
_SOURCE_LABEL_CN = {"depth": "深度中值", "bbox_estimate": "框高估算", "unavailable": "不可用"}
_ACTION_LABEL_CN = {"turn": "旋转对齐", "move": "直线位移"}


def _cam_label(cam_key) -> str:
    key = str(cam_key or "").strip().lower()
    return _CAM_LABEL_CN.get(key, str(cam_key or "").upper())


def _json_safe(value):
    if isinstance(value, dict):
        return {str(k): _json_safe(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_safe(v) for v in value]
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, (np.integer,)):
        return int(value)
    if isinstance(value, (np.floating,)):
        return float(value)
    if hasattr(value, "value") and not isinstance(value, (str, int, float, bool)):
        return _json_safe(value.value)
    return value


def _num(value):
    try:
        if value is None:
            return None
        return float(value)
    except (TypeError, ValueError):
        return None


def _fmt(value, spec: str) -> str:
    number = _num(value)
    if number is None:
        return "--"
    try:
        return format(number, spec)
    except (TypeError, ValueError):
        return "--"


def _progress_bar(progress) -> str:
    value = _num(progress) or 0.0
    filled = int(round(max(0.0, min(value, 1.0)) * 10))
    return "#" * filled + "-" * (10 - filled)


def _tcp_open(host: str, port: int, timeout: float = 0.8) -> bool:
    if not host:
        return False
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(timeout)
        result = sock.connect_ex((host, int(port)))
        sock.close()
        return result == 0
    except Exception:
        return False


def _http_ready(url: str, timeout: float = 1.2) -> dict:
    try:
        started = time.time()
        resp = requests.get(url, timeout=(min(timeout, 0.8), timeout))
        cost_ms = (time.time() - started) * 1000.0
        return {
            "online": resp.status_code == 200,
            "status_code": resp.status_code,
            "latency_ms": round(cost_ms, 1),
        }
    except Exception as err:
        return {"online": False, "error": str(err)[:160], "latency_ms": None}


def _task_payload(control_service) -> dict:
    try:
        task = _json_safe(control_service.get_task_status()) or {}
    except Exception as err:
        task = {"status": "0", "error": str(err)}

    code = str(task.get("status", "0"))
    task["status"] = code
    task["meta"] = get_status_meta(code)
    try:
        task["is_running"] = bool(control_service.is_task_running())
    except Exception:
        task["is_running"] = False
    return task


def _telemetry_payload(control_service, config: dict) -> dict:
    telemetry = {}
    controller = getattr(control_service, "robot_controller", None)
    if controller is not None and hasattr(controller, "get_robot_telemetry"):
        try:
            telemetry = _json_safe(controller.get_robot_telemetry()) or {}
        except Exception as err:
            telemetry = {"error": str(err)}

    now = time.time()
    last_update = _num(telemetry.get("last_update_time")) or 0.0
    fresh_sec = float(config.get("telemetry_fresh_sec", 3.0))
    age_ms = round((now - last_update) * 1000.0, 1) if last_update > 0 else None
    telemetry["telemetry_age_ms"] = age_ms
    telemetry["stale"] = age_ms is None or age_ms > fresh_sec * 1000.0
    return telemetry


def _rgbd_payload(control_service) -> dict:
    detector = getattr(control_service, "rgbd_detector", None)
    if detector is not None and hasattr(detector, "get_stream_status"):
        try:
            return _json_safe(detector.get_stream_status()) or {}
        except Exception:
            return {}
    return {}


def _jog_snapshot() -> dict:
    with _JOG_LOCK:
        return dict(_JOG_STATE)


def _thresholds_payload(config: dict) -> dict:
    return {
        "expect_distance_m": config.get("expect_distance_m", 2.0),
        "distance_tolerance_m": config.get("distance_error_threshold_m", 0.4),
        "angle_tolerance_deg": config.get("angle_error_threshold_degree", 15.0),
        "lost_timeout_sec": config.get("target_lost_time_threshold", 180),
        "ai_try_times": config.get("ai_try_times", 3),
        "assist_mode": 2,
    }


def _collect_overview(control_service, config: dict) -> dict:
    now = time.time()
    cams_info = config.get("rgb_cams_info") or {}
    ai_probes = config.get("debug_ai_probe_urls") or {
        "detector_8050": "http://10.21.33.205:8050/readyz",
        "detector_8010": "http://10.21.33.205:8010/readyz",
    }

    ai_futures = {
        name: _PROBE_POOL.submit(_http_ready, url, 1.2)
        for name, url in ai_probes.items()
    }
    cam_futures = {}
    for name, cinfo in cams_info.items():
        ip = cinfo.get("ip")
        port = int(cinfo.get("rtsp_port", 554) or 554)
        cam_futures[name] = _PROBE_POOL.submit(_tcp_open, ip, port, 0.7)

    telemetry = _telemetry_payload(control_service, config)
    chassis_online = bool(telemetry.get("is_online"))
    chassis_future = None
    if not chassis_online:
        chassis_future = _PROBE_POOL.submit(
            _tcp_open,
            config.get("robot_host", "10.21.33.103"),
            int(config.get("robot_tcp_port", 30003)),
            0.8,
        )

    ai_services = {}
    for name, future in ai_futures.items():
        try:
            ai_services[name] = future.result(timeout=2.0)
        except Exception as err:
            ai_services[name] = {"online": False, "error": str(err)[:120], "latency_ms": None}

    cameras = {}
    for name, cinfo in cams_info.items():
        try:
            port_open = bool(cam_futures[name].result(timeout=1.5))
        except Exception:
            port_open = False
        cameras[name] = {
            "ip": cinfo.get("ip", ""),
            "setting_angle_degree": cinfo.get("setting_angle_degree", 0),
            "rtsp_url": cinfo.get("rtsp_url", ""),
            "port_554_online": port_open,
            "stream": CAMERA_HUB.status(name),
        }

    if chassis_future is not None:
        try:
            chassis_online = bool(chassis_future.result(timeout=1.5))
        except Exception:
            chassis_online = False

    rgbd_status = _rgbd_payload(control_service)
    rgbd_ready = False
    for key in ("color_age_ms", "http_frame_age_ms"):
        age = _num(rgbd_status.get(key))
        if age is not None and age <= 3000:
            rgbd_ready = True
            break
    if not rgbd_ready and rgbd_status.get("mode") in (None, "", "http"):
        rgbd_ready = False

    telemetry["is_online"] = bool(telemetry.get("is_online")) or chassis_online

    return {
        "timestamp": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(now)),
        "server_ts": now,
        "host_service": {
            "online": True,
            "port": config.get("local_service_port", 35003),
            "task_running": bool(control_service.is_task_running()),
        },
        "chassis": telemetry,
        "ai_services": ai_services,
        "cameras": cameras,
        "rgbd_camera": {
            "topic_rgb": config.get("rgbd_cam_rgb_topic", "/camera/color/image_raw"),
            "topic_depth": config.get("rgbd_cam_depth_topic", "/camera/depth/image_raw"),
            "mode": rgbd_status.get("mode", config.get("rgbd_cam_mode", "http")),
            "is_data_ready": rgbd_ready,
            "stream": rgbd_status,
        },
    }


def _get_overview(control_service, config: dict) -> dict:
    ttl = float(config.get("debug_overview_cache_sec", 4.0))
    now = time.time()
    cached = _OVERVIEW_CACHE["data"]
    if cached is not None and now - _OVERVIEW_CACHE["ts"] < ttl:
        return cached

    with _OVERVIEW_REFRESH_LOCK:
        cached = _OVERVIEW_CACHE["data"]
        if cached is not None and time.time() - _OVERVIEW_CACHE["ts"] < ttl:
            return cached
        data = _collect_overview(control_service, config)
        _OVERVIEW_CACHE["data"] = data
        _OVERVIEW_CACHE["ts"] = time.time()
        return data


# ===================== 视频帧获取与标注 =====================
def _grab_frame(control_service, config: dict, cam_key: str, wait_sec: float = 0.0):
    if cam_key == "rgbd":
        detector = getattr(control_service, "rgbd_detector", None)
        if detector is not None and hasattr(detector, "get_latest_color_frame"):
            try:
                frame = detector.get_latest_color_frame(
                    max_age=float(config.get("rgbd_frame_max_age_sec", 2.0))
                )
                if frame is not None:
                    return frame
            except Exception:
                pass

        snapshot_url = config.get("rgbd_cam_http_url")
        if snapshot_url:
            try:
                resp = requests.get(snapshot_url, timeout=0.8)
                if resp.status_code == 200:
                    array = np.frombuffer(resp.content, np.uint8)
                    frame = cv2.imdecode(array, cv2.IMREAD_COLOR)
                    if frame is not None:
                        return frame
            except Exception:
                pass
        return None

    cams_info = config.get("rgb_cams_info") or {}
    cinfo = cams_info.get(cam_key)
    if not cinfo:
        return None
    try:
        return CAMERA_HUB.get_frame(
            cam_key,
            cinfo.get("rtsp_url"),
            max_age=float(config.get("rtsp_frame_max_age_sec", 3.0)),
            wait_sec=wait_sec,
            capture_fps=float(config.get("rtsp_capture_fps", 8)),
        )
    except Exception:
        return None


def _resize_frame(frame, width: int):
    if not width or width <= 0 or frame.shape[1] <= width:
        return frame, 1.0
    scale = width / float(frame.shape[1])
    target_h = max(1, int(round(frame.shape[0] * scale)))
    resized = cv2.resize(frame, (width, target_h), interpolation=cv2.INTER_AREA)
    return resized, scale


def _hud_lines(cam_key: str, state: dict):
    status = state.get("status") or {}
    vision = state.get("vision") or {}
    work = state.get("work") or {}
    scan = state.get("scan") or {}
    action = state.get("action") or {}

    code = str(status.get("code", "0"))
    target = _num(vision.get("distance_target_m"))
    cam_label = _cam_label(cam_key)

    lines = [
        (f"M20S 逼近调试 | 相机 {cam_label} | {time.strftime('%H:%M:%S')}",
         (240, 246, 252)),
        (f"状态 [{code}] {_STATUS_HUD.get(code, '未知')}", (56, 189, 248)),
    ]

    if vision.get("visible") and _num(vision.get("distance_m")) is not None:
        lines.append((
            f"目标锁定 | 距离 {_fmt(vision.get('distance_m'), '.2f')}m"
            f" | 期望 {_fmt(target, '.2f')}m",
            (74, 222, 128),
        ))
        lines.append((
            f"偏航误差 {_fmt(vision.get('yaw_error_deg'), '+.1f')}°"
            f" | 置信度 {_fmt(vision.get('confidence'), '.2f')}",
            (74, 222, 128),
        ))
        src = _SOURCE_LABEL_CN.get(str(vision.get("distance_source") or ""), "--")
        quality = vision.get("quality_ok")
        quality_text = "通过" if quality is True else ("未通过" if quality is False else "--")
        valid_ratio = _num(vision.get("depth_valid_ratio"))
        valid_text = f"{valid_ratio * 100:.0f}%" if valid_ratio is not None else "--"
        lines.append((
            f"深度 {_fmt(vision.get('depth_distance_m'), '.2f')}m | 来源 {src}"
            f" | 框高估算 {_fmt(vision.get('distance_bbox_estimate_m'), '.2f')}m"
            f" | 有效像素 {valid_text} | 质量 {quality_text}",
            (148, 163, 184),
        ))
        color_size = vision.get("color_size")
        depth_size = vision.get("depth_size")
        if color_size and depth_size:
            confirm = _num(vision.get("confirm_frames")) or 0
            need = _num(vision.get("confirm_required")) or 0
            confirm_text = f" | 确认 {int(confirm)}/{int(need)}" if need > 0 else ""
            lines.append((
                f"彩色 {color_size[0]}x{color_size[1]} | 深度 {depth_size[0]}x{depth_size[1]}"
                f" | 深度区域 {vision.get('depth_roi')}{confirm_text}",
                (148, 163, 184),
            ))
    else:
        lines.append((
            f"目标丢失 | 距离 -- | 期望 {_fmt(target, '.2f')}m",
            (251, 191, 36),
        ))
        source = vision.get("source")
        if source and source != cam_key:
            lines.append((f"上次见于 {_cam_label(source)}", (251, 191, 36)))

    lines.append((
        f"推理 {_fmt(work.get('ai_ms'), '.0f')}ms | 帧龄 {_fmt(vision.get('frame_age_ms'), '.0f')}ms"
        f" | 周期 {_fmt(work.get('loop_ms'), '.0f')}ms",
        (203, 213, 225),
    ))

    scan_ts = _num(scan.get("updated_at")) or 0.0
    scan_now = _num(state.get("now")) or time.time()
    if scan.get("camera") and scan_now - scan_ts < 6.0:
        hit = "命中" if scan.get("hit") else "未命中"
        lines.append((
            f"扫描 {_cam_label(scan.get('camera'))} [{scan.get('index')}/{scan.get('total')}]"
            f" {hit} {_fmt(scan.get('detect_ms'), '.0f')}ms",
            (148, 163, 184),
        ))

    if action.get("active"):
        progress = _num(action.get("progress")) or 0.0
        action_key = str(action.get("name") or "")
        action_name = _ACTION_LABEL_CN.get(action_key, action_key or "执行中")
        lines.append((
            f"动作 {action_name} [{_progress_bar(progress)}] {int(round(progress * 100))}%",
            (250, 204, 21),
        ))

    lost_sec = _num(work.get("lost_sec"))
    lost_timeout = _num(work.get("lost_timeout"))
    if not vision.get("visible") and lost_sec and lost_timeout:
        lines.append((
            f"丢失倒计时 {lost_sec:.1f}s / {lost_timeout:.0f}s",
            (248, 113, 113),
        ))

    if status.get("task_id"):
        lines.append((f"任务 {status.get('task_id')}", (148, 163, 184)))

    return lines


def _draw_hud(img, cam_key: str, state: dict):
    h, w = img.shape[:2]
    lines = _hud_lines(cam_key, state)
    scale = 1.0 if w >= 900 else 0.85

    sizes = [text_size(text, scale) for text, _ in lines]
    max_text_w = max(size[0] for size in sizes)
    line_h = max(size[1] for size in sizes) + 5
    pad = 10
    x0, y0 = 10, 10
    panel_w = max_text_w + pad * 2
    panel_h = line_h * len(lines) + pad

    backdrop = img.copy()
    cv2.rectangle(backdrop, (x0, y0), (x0 + panel_w, y0 + panel_h), (6, 10, 18), -1)
    cv2.addWeighted(backdrop, 0.66, img, 0.34, 0, img)

    cursor = y0 + pad
    for text, color in lines:
        draw_text(img, text, (x0 + pad, cursor), color, scale)
        cursor += line_h


def _draw_vision_box(img, vision: dict, scale: float):
    bbox = vision.get("bbox")
    if not bbox or len(bbox) < 4:
        return
    h, w = img.shape[:2]
    try:
        x1 = int(round(float(bbox[0]) * scale))
        y1 = int(round(float(bbox[1]) * scale))
        x2 = int(round(float(bbox[2]) * scale))
        y2 = int(round(float(bbox[3]) * scale))
    except (TypeError, ValueError):
        return

    x1, x2 = sorted((max(0, min(w - 1, x1)), max(0, min(w - 1, x2))))
    y1, y2 = sorted((max(0, min(h - 1, y1)), max(0, min(h - 1, y2))))
    if x2 - x1 < 2 or y2 - y1 < 2:
        return

    cv2.rectangle(img, (x1, y1), (x2, y2), (34, 197, 94), 2)
    cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
    cv2.circle(img, (cx, cy), 5, (239, 68, 68), -1)
    cv2.line(img, (w // 2, h // 2), (cx, cy), (14, 165, 233), 1, cv2.LINE_AA)

    label = _cam_label(vision.get("source") or "目标")
    confidence = _num(vision.get("confidence"))
    if confidence is not None:
        label += f" {confidence:.2f}"
    draw_text(img, label, (x1, max(y1 - 28, 2)), (34, 197, 94), 0.9)


def _annotate_frame(frame, cam_key: str, state: dict, config: dict,
                    show_overlay: bool = True, width: int = None):
    img = frame.copy()
    if width is None:
        width = int(config.get("debug_stream_width", 960))
    img, scale = _resize_frame(img, width)

    h, w = img.shape[:2]
    vision = state.get("vision") or {}

    if vision.get("visible") and str(vision.get("source")) == cam_key:
        _draw_vision_box(img, vision, scale)

    cv2.drawMarker(
        img,
        (w // 2, h // 2),
        (250, 204, 21),
        markerType=cv2.MARKER_CROSS,
        markerSize=26,
        thickness=1,
    )

    if show_overlay:
        _draw_hud(img, cam_key, state)
    return img


def _placeholder_frame(cam_key: str, state: dict, config: dict):
    width = int(config.get("debug_stream_width", 960) or 960)
    height = max(360, int(width * 9 / 16))
    img = np.full((height, width, 3), (13, 19, 31), np.uint8)

    draw_text(img, "无信号", (40, height - 150), (71, 85, 105), 2.0)
    draw_text(img, f"相机 {_cam_label(cam_key)} · 等待画面", (40, height - 92),
              (100, 116, 139), 1.1)

    rgbd = cam_key == "rgbd"
    hint = "深度相机：检查 ROS2 话题与 18095 桥接" if rgbd else "RTSP 取流正在重连"
    draw_text(img, hint, (40, height - 40), (71, 85, 105), 0.9)

    _draw_hud(img, cam_key, state)
    return img


def _encode_jpeg(frame, quality: int):
    quality = max(40, min(int(quality), 95))
    ok, buffer = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
    if not ok:
        return None
    return buffer.tobytes()


# ===================== 路由注册 =====================
def register_debug_routes(app: flask.Flask, control_service, config: dict):
    """注册调试页面及相关 API 路由"""

    detector_client = InternalDetectorClient(config)

    @app.route("/", methods=["GET"])
    @app.route("/debug", methods=["GET"])
    def debug_page():
        return flask.Response(HTML_TEMPLATE, mimetype="text/html")

    @app.route("/api/debug/overview", methods=["GET"])
    def debug_overview():
        data = _get_overview(control_service, config)
        return flask.jsonify({"code": 0, "data": data})

    @app.route("/api/debug/live", methods=["GET"])
    def debug_live():
        now = time.time()
        cameras = {}
        for name, cinfo in (config.get("rgb_cams_info") or {}).items():
            cameras[name] = {
                "ip": cinfo.get("ip", ""),
                "setting_angle_degree": cinfo.get("setting_angle_degree", 0),
                "stream": CAMERA_HUB.status(name),
            }

        data = {
            "server_ts": now,
            "server_time": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(now)),
            "task": _task_payload(control_service),
            "runtime": RUNTIME_STATE.snapshot(include_history=True),
            "chassis": _telemetry_payload(control_service, config),
            "rgbd": _rgbd_payload(control_service),
            "cameras": cameras,
            "jog": _jog_snapshot(),
            "thresholds": _thresholds_payload(config),
        }
        return flask.jsonify({"code": 0, "data": data})

    @app.route("/api/debug/live.mjpg", methods=["GET"])
    def debug_live_mjpg():
        cam_key = flask.request.args.get("cam", "rgbd")
        if cam_key != "rgbd" and cam_key not in (config.get("rgb_cams_info") or {}):
            return flask.jsonify({"code": 400, "message": f"未知相机: {cam_key}"}), 400

        overlay = flask.request.args.get("overlay", "1") in ("1", "true", "yes")
        fps = max(2, min(int(config.get("debug_stream_fps", 10) or 10), 25))
        width = int(config.get("debug_stream_width", 960) or 960)
        quality = int(config.get("debug_stream_jpeg_quality", 70) or 70)
        interval = 1.0 / fps

        def generate():
            first = True
            while True:
                started = time.time()
                wait_sec = 0.8 if first else 0.0
                first = False
                try:
                    frame = _grab_frame(control_service, config, cam_key, wait_sec=wait_sec)
                    state = RUNTIME_STATE.overlay_snapshot()
                    if frame is None:
                        output = _placeholder_frame(cam_key, state, config)
                    else:
                        output = _annotate_frame(
                            frame,
                            cam_key,
                            state,
                            config,
                            show_overlay=overlay,
                            width=width,
                        )
                    payload = _encode_jpeg(output, quality)
                except Exception as err:
                    logging.debug(f"调试视频帧生成异常: {err}")
                    payload = None

                if payload:
                    yield (
                        b"--frame\r\n"
                        b"Content-Type: image/jpeg\r\n"
                        b"Content-Length: " + str(len(payload)).encode("ascii") + b"\r\n\r\n"
                        + payload + b"\r\n"
                    )

                remain = interval - (time.time() - started)
                if remain > 0:
                    time.sleep(remain)

        response = flask.Response(
            flask.stream_with_context(generate()),
            mimetype="multipart/x-mixed-replace; boundary=frame",
        )
        response.headers["Cache-Control"] = "no-store, no-cache, must-revalidate, max-age=0"
        response.headers["Pragma"] = "no-cache"
        response.headers["X-Accel-Buffering"] = "no"
        return response

    @app.route("/api/debug/snapshot", methods=["GET"])
    def debug_snapshot():
        cam_key = flask.request.args.get("cam", "rgbd")
        overlay = flask.request.args.get("overlay", "1") in ("1", "true", "yes")
        frame = _grab_frame(control_service, config, cam_key, wait_sec=0.6)
        if frame is None:
            return flask.jsonify({
                "code": 404,
                "message": f"相机 [{cam_key}] 暂无可用的图像帧",
            }), 404

        output = _annotate_frame(
            frame,
            cam_key,
            RUNTIME_STATE.overlay_snapshot(),
            config,
            show_overlay=overlay,
            width=0,
        )
        payload = _encode_jpeg(output, 82)
        if payload is None:
            return flask.jsonify({"code": 500, "message": "JPEG 编码失败"}), 500
        return flask.Response(payload, mimetype="image/jpeg")

    @app.route("/api/debug/test_detect", methods=["POST"])
    def debug_test_detect():
        req_data = flask.request.get_json(silent=True) or {}
        cam_key = req_data.get("cam", "rgbd")
        detector_url = req_data.get("detector_url") or config.get(
            "target_detector_base_url", "http://10.21.33.205:8050/v1/infer"
        )
        labels = req_data.get("labels", config.get("target_detector_labels", ["person"]))
        if isinstance(labels, str):
            labels = [item.strip() for item in labels.split(",") if item.strip()]
        confidence = float(req_data.get("confidence", config.get("target_detector_confidence", 0.35)))

        frame = None
        depth = None
        depth_caminfo = None
        if cam_key == "rgbd":
            rgbd_data = control_service.rgbd_detector.get_rgbd_and_caminfo()
            if rgbd_data:
                frame, depth, depth_caminfo = rgbd_data
        if frame is None:
            frame = _grab_frame(control_service, config, cam_key, wait_sec=1.0)
        if frame is None:
            return flask.jsonify({
                "code": 404,
                "message": f"相机 [{cam_key}] 暂无可用图像，无法执行检测",
            }), 404

        h, w = frame.shape[:2]
        started = time.time()
        det_result = detector_client.detect_image(
            bgr_img=frame,
            service_url=detector_url,
            target_labels=labels,
            confidence=confidence,
        )
        cost_ms = (time.time() - started) * 1000.0

        annotated = frame.copy()
        cx0, cy0 = w // 2, h // 2
        if cam_key == "rgbd":
            try:
                _color_intr = control_service.rgbd_detector._get_color_intrinsics(w, h)
                cx0 = int(round(_color_intr["cx"]))
                cy0 = int(round(_color_intr["cy"]))
            except Exception:
                pass
        cv2.drawMarker(annotated, (cx0, cy0), (0, 255, 255), cv2.MARKER_CROSS, 28, 1)

        detection_details = None
        if det_result:
            rect_int = det_result[0]
            x1, y1, x2, y2 = rect_int
            cx, cy = int((x1 + x2) / 2.0), int((y1 + y2) / 2.0)

            if cam_key == "rgbd":
                mount_angle = float(config.get("rgbd_cam_setting_angle_degree", 0.0))
                try:
                    fx_pix = float(
                        control_service.rgbd_detector._get_color_intrinsics(w, h)["fx"]
                    )
                except Exception:
                    fx_pix = float(config.get("rgbd_cam_fx", 541.0))
            else:
                cam_meta = (config.get("rgb_cams_info") or {}).get(cam_key, {})
                mount_angle = float(cam_meta.get("setting_angle_degree", 0.0))
                fx_pix = float(cam_meta.get("fx_pix", 541.0))

            intrinsic_angle = -np.degrees(np.arctan((cx - cx0) / max(fx_pix, 1e-6)))
            yaw_error = intrinsic_angle + mount_angle

            cv2.rectangle(annotated, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.circle(annotated, (cx, cy), 6, (0, 0, 255), -1)
            cv2.line(annotated, (cx0, cy0), (cx, cy), (0, 165, 255), 1, cv2.LINE_AA)
            draw_text(
                annotated,
                f"偏航 {yaw_error:+.1f}° | 像素偏差 {cx - cx0}px",
                (x1, max(y1 - 28, 2)),
                (0, 255, 0),
                0.9,
            )

            detection_details = {
                "bbox": rect_int,
                "center": [cx, cy],
                "pixel_dx": cx - cx0,
                "intrinsic_angle_deg": round(intrinsic_angle, 2),
                "mount_angle_deg": mount_angle,
                "target_yaw_error_deg": round(yaw_error, 2),
            }

            if (
                cam_key == "rgbd"
                and depth is not None
                and depth_caminfo is not None
                and not control_service.is_task_running()
            ):
                try:
                    calc = control_service.rgbd_detector.calculate_target_positon_with_rgbd_cam(
                        rect_int,
                        depth_caminfo,
                        depth,
                        color_size=(w, h),
                        target_label=(labels[0] if labels and len(labels) == 1 else None),
                    )
                except Exception as err:
                    logging.warning(f"调试测距异常: {err}")
                    calc = None
                if calc:
                    _, trg, meta = calc
                    detection_details["depth_measurement"] = meta
                    detection_details["trg_xyz"] = (
                        [round(float(v), 3) for v in trg] if trg is not None else None
                    )
                    if meta.get("distance_m") is not None:
                        source_label = _SOURCE_LABEL_CN.get(
                            str(meta.get("distance_source") or ""),
                            str(meta.get("distance_source") or "--"),
                        )
                        draw_text(
                            annotated,
                            f"距离 {meta['distance_m']:.2f}m | 来源 {source_label} "
                            f"| 质量 {'通过' if meta.get('quality_ok') else '未通过'}",
                            (x1, min(y2 + 6, h - 30)),
                            (0, 255, 0) if meta.get("quality_ok") else (0, 165, 255),
                            0.9,
                        )
                else:
                    detection_details["depth_measurement"] = None

        banner = (
            f"相机 {_cam_label(cam_key)} | {w}x{h} | 推理 {cost_ms:.1f}ms"
            f" | 命中 {'是' if detection_details is not None else '否'}"
        )
        draw_text(annotated, banner, (12, 8), (255, 255, 255), 0.9)

        annotated, _ = _resize_frame(annotated, int(config.get("debug_stream_width", 960)))
        payload = _encode_jpeg(annotated, 78)
        image_b64 = "data:image/jpeg;base64," + base64.b64encode(payload).decode("ascii")

        return flask.jsonify({
            "code": 0,
            "detected": detection_details is not None,
            "inference_time_ms": round(cost_ms, 1),
            "detection": detection_details,
            "image_url": image_b64,
        })

    @app.route("/api/debug/logs", methods=["GET"])
    def debug_logs():
        since_arg = flask.request.args.get("since")
        with _LOG_LOCK:
            items = list(LOG_BUFFER)
            last_seq = _LOG_SEQ

        if since_arg is None:
            logs = items[-150:]
        else:
            try:
                since = int(since_arg)
            except (TypeError, ValueError):
                since = 0
            logs = [item for item in items if item["seq"] > since]

        return flask.jsonify({"code": 0, "logs": logs, "last_seq": last_seq})

    @app.route("/api/debug/logs/clear", methods=["POST"])
    def debug_logs_clear():
        # 只清空调试台的内存环形缓冲，磁盘日志文件保持完整
        with _LOG_LOCK:
            LOG_BUFFER.clear()
            last_seq = _LOG_SEQ
        return flask.jsonify({"code": 0, "message": "调试台日志已清空（磁盘日志不受影响）", "last_seq": last_seq})

    @app.route("/api/debug/events/clear", methods=["POST"])
    def debug_events_clear():
        RUNTIME_STATE.clear_events()
        return flask.jsonify({"code": 0, "message": "过程事件流已清空"})

    def _run_jog(controller, action: str, req: dict):
        message = ""
        ok = False
        try:
            if action == "stand":
                ok = bool(controller.stand())
                message = "站立指令已下发" if ok else "站立指令下发失败：底盘链路异常"
            elif action == "lie_down":
                ok = bool(controller.lie_down())
                message = "趴下指令已下发" if ok else "趴下指令下发失败：底盘链路异常"
            elif action == "mode_assist":
                ok = bool(controller.ensure_assist_mode())
                message = "已切换到辅助模式 (Mode 2)" if ok else "辅助模式切换失败：底盘链路异常"
            elif action == "mode_regular":
                ok = bool(controller.end_assist_session())
                message = "已恢复常规模式 (Mode 0)，手柄可直接操控" if ok else "常规模式切换失败：底盘链路异常"
            elif action == "turn":
                angle = float(req.get("angle", 15.0) or 15.0)
                angle = max(min(angle, 180.0), -180.0)
                # 手动微调按按钮标注角度精确执行，不套用逼近算法的 18°~34.4° 限幅
                ok = bool(controller.turn_a_angle_rad(float(np.radians(angle)), angle, clamp=False))
                message = (
                    f"旋转 {angle:+.1f}° 已执行" if ok else
                    f"旋转 {angle:+.1f}° 未执行：底盘未就绪或链路异常"
                )
            elif action == "move":
                dist = float(req.get("dist", 0.5) or 0.5)
                ok = bool(controller.move_a_vector_m((dist, 0.0, 0.0)))
                direction = "前进" if dist >= 0 else "后退"
                message = (
                    f"{direction} {abs(dist):.2f}m 已执行" if ok else
                    f"{direction} {abs(dist):.2f}m 未执行：底盘未就绪或链路异常"
                )
            else:
                message = f"未知动作: {action}"
            if not ok:
                logging.warning(f"调试台底盘动作未执行成功: [{action}] {message}")
        except Exception as err:
            logging.error(f"底盘手动微调异常: {err}")
            message = f"动作异常: {err}"
        finally:
            with _JOG_LOCK:
                _JOG_STATE.update({
                    "busy": False,
                    "finished_at": time.time(),
                    "message": message,
                })

    @app.route("/api/debug/jog", methods=["POST"])
    def debug_jog():
        req = flask.request.get_json(silent=True) or {}
        action = str(req.get("action") or "")
        controller = getattr(control_service, "robot_controller", None)
        if controller is None:
            return flask.jsonify({"code": 500, "message": "底盘控制器未初始化"})

        if action == "cancel":
            task_stopped = False
            try:
                if control_service.is_task_running():
                    control_service.suspend_current_task()
                    task_stopped = True
            except Exception as err:
                logging.warning(f"调试台急停时中止任务异常: {err}")
            controller.stop()
            if not task_stopped:
                controller.end_assist_session()
            message = (
                "已急停并中止当前任务，底盘已恢复常规模式" if task_stopped else "已下发急停，运动循环已中断"
            )
            with _JOG_LOCK:
                _JOG_STATE.update({
                    "busy": False,
                    "finished_at": time.time(),
                    "message": message,
                })
            logging.warning(f"调试台：手动急停/取消，{message}")
            return flask.jsonify({"code": 0, "message": message})

        if action not in _ACTION_NAMES:
            return flask.jsonify({"code": 400, "message": f"未知动作类型: {action}"})

        try:
            task_running = bool(control_service.is_task_running())
        except Exception:
            task_running = False

        if task_running and action in ("turn", "move", "stand", "lie_down"):
            return flask.jsonify({
                "code": 409,
                "message": "任务运行中，禁止手动底盘动作。请先停止任务，或使用急停/取消。",
            })
        if task_running and action == "mode_regular":
            return flask.jsonify({
                "code": 409,
                "message": "任务运行中不能切回常规模式，请先中止任务（算法需要辅助模式）。",
            })

        with _JOG_LOCK:
            if _JOG_STATE["busy"]:
                return flask.jsonify({
                    "code": 409,
                    "message": f"上一条动作 [{_JOG_STATE.get('action')}] 尚未结束",
                })
            _JOG_STATE.update({
                "busy": True,
                "action": action,
                "started_at": time.time(),
                "finished_at": 0.0,
                "message": f"{_ACTION_NAMES.get(action, action)} 执行中...",
            })

        logging.info(f"调试台：异步执行底盘动作 [{action}] {req}")
        thread = threading.Thread(
            target=_run_jog,
            args=(controller, action, req),
            daemon=True,
            name=f"debug-jog-{action}",
        )
        thread.start()

        return flask.jsonify({
            "code": 0,
            "message": f"{_ACTION_NAMES.get(action, action)} 已下发，执行进度见实时面板",
        })


# ===================== 内嵌式前端（无外部依赖，深色现场调试主题） =====================
HTML_TEMPLATE = """<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>M20S 目标逼近过程可视化</title>
<style>
  :root {
    --bg: #070b14;
    --panel: #0f172a;
    --panel-2: #111c31;
    --border: #22314d;
    --text: #e2e8f0;
    --muted: #8ba0bd;
    --accent: #38bdf8;
    --green: #22c55e;
    --amber: #f59e0b;
    --red: #ef4444;
    --purple: #a78bfa;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; }
  html, body { height: 100%; background: var(--bg); color: var(--text); }
  body {
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", "Microsoft YaHei", sans-serif;
    font-size: 13.5px;
    line-height: 1.45;
    padding: 10px 12px;
    overflow: hidden;
  }
  .app { height: 100%; display: flex; flex-direction: column; gap: 10px; }
  .topbar {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 12px;
    flex-wrap: nowrap;
    padding: 0 2px 8px;
    border-bottom: 1px solid var(--border);
    flex: 0 0 auto;
  }
  .brand { display: flex; align-items: center; gap: 10px; min-width: 0; }
  .logo {
    width: 38px; height: 38px; border-radius: 10px;
    display: flex; align-items: center; justify-content: center;
    font-weight: 800; font-size: 13px; letter-spacing: 0.3px;
    color: #04101f; flex: 0 0 auto;
    background: linear-gradient(135deg, #38bdf8, #22d3ee 55%, #34d399);
    box-shadow: 0 0 24px rgba(56, 189, 248, 0.25);
  }
  h1 { font-size: 16px; font-weight: 650; letter-spacing: 0.2px; white-space: nowrap; }
  .sub { font-size: 11px; color: var(--muted); margin-top: 1px; white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
  .top-actions { display: flex; align-items: center; gap: 6px; flex-wrap: nowrap; flex: 0 0 auto; }
  .badge, .pill {
    display: inline-flex; align-items: center; gap: 5px;
    padding: 4px 9px; border-radius: 999px;
    font-size: 11.5px; font-weight: 600; white-space: nowrap;
    border: 1px solid var(--border);
    background: rgba(148, 163, 184, 0.08);
    color: var(--muted);
    transition: all 0.25s ease;
  }
  .workspace {
    flex: 1 1 auto; min-height: 0;
    display: grid; grid-template-columns: minmax(0, 1.62fr) minmax(376px, 0.92fr);
    gap: 10px;
  }
  .left-col, .right-col { min-width: 0; min-height: 0; display: flex; flex-direction: column; gap: 10px; }
  .pill-run { color: #7dd3fc; border-color: rgba(56, 189, 248, 0.55); background: rgba(56, 189, 248, 0.12); }
  .pill-idle { color: #94a3b8; }
  .live-dot {
    width: 8px; height: 8px; border-radius: 50%; background: var(--green);
    box-shadow: 0 0 0 0 rgba(34, 197, 94, 0.6);
    animation: livePulse 1.8s infinite;
  }
  .live-dot.off { background: var(--red); animation: none; }
  @keyframes livePulse {
    0% { box-shadow: 0 0 0 0 rgba(34, 197, 94, 0.55); }
    70% { box-shadow: 0 0 0 8px rgba(34, 197, 94, 0); }
    100% { box-shadow: 0 0 0 0 rgba(34, 197, 94, 0); }
  }
  .card {
    background: linear-gradient(180deg, rgba(24, 38, 62, 0.55), rgba(15, 23, 42, 0.92));
    border: 1px solid var(--border);
    border-radius: 12px;
    padding: 10px 12px;
    min-width: 0;
    box-shadow: 0 10px 34px rgba(2, 8, 23, 0.28);
  }
  .card-head {
    display: flex; align-items: center; justify-content: space-between; gap: 10px;
    margin-bottom: 8px; flex-wrap: wrap;
  }
  .card h2 { font-size: 13px; font-weight: 650; color: #cbd5e1; letter-spacing: 0.3px; }
  .muted { color: var(--muted); font-size: 11.5px; }

  /* 状态机时间轴 */
  .stage-card { flex: 0 0 auto; padding: 8px 14px 10px; }
  .stage-head { display: flex; justify-content: space-between; align-items: center; gap: 12px; flex-wrap: wrap; margin-bottom: 8px; }
  .stage-title { font-size: 16px; font-weight: 700; letter-spacing: 0.3px; }
  .stage-desc { color: var(--muted); font-size: 11.5px; margin-top: 1px; }
  .stage-meta { color: var(--muted); font-size: 11.5px; font-family: ui-monospace, Consolas, monospace; }
  .timeline { display: grid; grid-template-columns: repeat(5, 1fr); gap: 0; position: relative; }
  .timeline::before {
    content: ""; position: absolute; left: 8%; right: 8%; top: 10px; height: 2px;
    background: #1e293b; border-radius: 2px;
  }
  .step { position: relative; display: flex; flex-direction: column; align-items: center; gap: 5px; z-index: 1; }
  .step::before {
    content: ""; width: 21px; height: 21px; border-radius: 50%;
    border: 2px solid #334155; background: #0b1220;
    transition: all 0.25s ease;
  }
  .step span { font-size: 11px; color: #64748b; }
  .step.done::before { border-color: #0ea5e9; background: rgba(14, 165, 233, 0.25); }
  .step.done span { color: #7dd3fc; }
  .step.active::before {
    border-color: var(--accent);
    background: radial-gradient(circle, #38bdf8 0%, #0284c7 70%);
    box-shadow: 0 0 16px rgba(56, 189, 248, 0.55);
    transform: scale(1.1);
  }
  .step.active span { color: #bae6fd; font-weight: 600; }
  .step.success::before { border-color: var(--green); background: radial-gradient(circle, #4ade80 0%, #15803d 70%); box-shadow: 0 0 16px rgba(34, 197, 94, 0.55); }
  .step.error::before { border-color: var(--red); background: radial-gradient(circle, #f87171 0%, #b91c1c 70%); box-shadow: 0 0 16px rgba(239, 68, 68, 0.55); }

  /* 视频 */
  .video-card { flex: 1 1 auto; min-height: 0; display: flex; flex-direction: column; padding: 8px 12px 10px; }
  .video-card .card-head { flex: 0 0 auto; }
  .cam-tabs { display: flex; gap: 5px; flex-wrap: wrap; }
  .cam-tab {
    display: inline-flex; align-items: center; gap: 5px;
    padding: 4px 9px; border-radius: 7px;
    background: #0b1220; border: 1px solid var(--border);
    color: var(--muted); font-size: 11.5px; cursor: pointer;
    transition: all 0.2s ease;
  }
  .cam-tab:hover { border-color: #3b82f6; color: #cbd5e1; }
  .cam-tab.active { background: rgba(56, 189, 248, 0.14); border-color: var(--accent); color: #7dd3fc; font-weight: 600; }
  .dot { width: 7px; height: 7px; border-radius: 50%; background: #475569; }
  .dot.on { background: var(--green); box-shadow: 0 0 8px rgba(34, 197, 94, 0.65); }
  .video-wrap {
    position: relative; width: 100%; flex: 1 1 auto; min-height: 150px;
    background: #030712; border: 1px solid #1e293b; border-radius: 10px; overflow: hidden;
  }
  .video-wrap img { width: 100%; height: 100%; object-fit: contain; display: block; }
  .video-empty {
    position: absolute; inset: 0; display: flex; align-items: center; justify-content: center;
    color: #64748b; font-size: 13px; text-align: center; padding: 20px;
    background: radial-gradient(circle at center, rgba(15, 23, 42, 0.35), rgba(3, 7, 18, 0.85));
  }
  .video-tag {
    position: absolute; right: 10px; bottom: 10px;
    background: rgba(3, 7, 18, 0.78); border: 1px solid rgba(56, 189, 248, 0.3);
    color: #7dd3fc; border-radius: 6px; padding: 3px 8px; font-size: 11px;
    font-family: ui-monospace, Consolas, monospace;
  }
  .metrics { flex: 0 0 auto; display: grid; grid-template-columns: repeat(8, minmax(0, 1fr)); gap: 6px; margin-top: 8px; }
  .metric {
    background: rgba(2, 6, 23, 0.55); border: 1px solid #1e293b; border-radius: 8px;
    padding: 5px 8px; min-width: 0;
  }
  .metric-label { font-size: 10px; color: var(--muted); }
  .metric-value { font-size: 15px; font-weight: 700; font-family: ui-monospace, Consolas, monospace; margin-top: 1px; white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
  .metric-sub { font-size: 9.5px; color: #64748b; white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
  .metric.good .metric-value { color: var(--green); }
  .metric.warn .metric-value { color: var(--amber); }
  .metric.bad .metric-value { color: var(--red); }

  /* 右侧控制与闭环面板 */
  .control-card, .vision-card { flex: 0 0 auto; }
  .gauge-row { margin-bottom: 8px; }
  .gauge-head { display: flex; justify-content: space-between; font-size: 11.5px; color: var(--muted); margin-bottom: 4px; }
  .gauge-head b { color: #e2e8f0; font-family: ui-monospace, Consolas, monospace; }
  .gauge { position: relative; height: 8px; border-radius: 6px; background: #0b1220; border: 1px solid #1e293b; overflow: hidden; }
  .gauge-band { position: absolute; top: 0; bottom: 0; background: rgba(34, 197, 94, 0.18); border-left: 1px dashed rgba(34, 197, 94, 0.6); border-right: 1px dashed rgba(34, 197, 94, 0.6); }
  .gauge-fill { position: absolute; top: 0; bottom: 0; left: 0; width: 0; background: linear-gradient(90deg, #0ea5e9, #38bdf8); transition: width 0.25s linear; }
  .gauge-fill.yaw { background: linear-gradient(90deg, #8b5cf6, #a78bfa); }
  .gauge-marker { position: absolute; top: -2px; bottom: -2px; width: 2px; background: #f8fafc; box-shadow: 0 0 6px rgba(248, 250, 252, 0.8); }
  .gauge-scale { display: flex; justify-content: space-between; font-size: 9.5px; color: #64748b; margin-top: 3px; gap: 6px; }
  .bar { height: 7px; border-radius: 5px; background: #0b1220; border: 1px solid #1e293b; overflow: hidden; }
  .bar-fill { height: 100%; width: 0; background: #475569; transition: width 0.25s linear; }
  .bar-fill.success { background: linear-gradient(90deg, #16a34a, #4ade80); }
  .bar-fill.warn { background: linear-gradient(90deg, #d97706, #fbbf24); }
  .bar-fill.danger { background: linear-gradient(90deg, #dc2626, #f87171); }
  .bar-fill.action { background: linear-gradient(90deg, #7c3aed, #a78bfa); }
  .mini-grid { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 7px; margin-top: 7px; }
  .lost-box, .action-box, .scan-box {
    background: rgba(2, 6, 23, 0.5); border: 1px solid #1e293b; border-radius: 8px;
    padding: 6px 9px; margin-top: 7px; min-width: 0;
  }
  .mini-grid .lost-box, .mini-grid .action-box { margin-top: 0; }
  .lost-box.danger { border-color: rgba(239, 68, 68, 0.5); background: rgba(127, 29, 29, 0.16); }
  .lost-box.success { border-color: rgba(34, 197, 94, 0.4); background: rgba(6, 78, 59, 0.14); }
  .scan-box { color: var(--muted); font-size: 11px; white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
  .scan-box.active { color: #7dd3fc; border-color: rgba(56, 189, 248, 0.4); }

  /* 遥测 */
  .telem-grid { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 7px; }
  .telem-grid > div { background: rgba(2, 6, 23, 0.5); border: 1px solid #1e293b; border-radius: 7px; padding: 7px 9px; display: flex; justify-content: space-between; gap: 8px; }
  .telem-grid span { color: var(--muted); font-size: 11.5px; }
  .telem-grid b { font-size: 12px; font-weight: 600; font-family: ui-monospace, Consolas, monospace; }
  .telem-grid b.ok { color: var(--green); }
  .telem-grid b.bad { color: var(--red); }

  /* 图表 */
  .chart-title { display: flex; justify-content: space-between; align-items: center; margin-bottom: 4px; font-size: 11.5px; color: var(--muted); }
  canvas { width: 100%; display: block; border-radius: 8px; background: #080e1a; border: 1px solid #1a2740; }
  #chart-yaw { margin-top: 8px; }

  /* 事件流 */
  .event-feed { flex: 1 1 auto; min-height: 0; overflow-y: auto; display: flex; flex-direction: column; gap: 5px; padding-right: 2px; }
  .event {
    display: grid; grid-template-columns: 52px 38px minmax(0, 1fr); gap: 6px; align-items: baseline;
    padding: 4px 7px; border-radius: 6px; background: rgba(2, 6, 23, 0.45);
    border-left: 2px solid #334155; font-size: 11.5px;
  }
  .event-time { color: #64748b; font-family: ui-monospace, Consolas, monospace; font-size: 10.5px; }
  .event-level { font-size: 10px; color: #94a3b8; }
  .event-msg { color: #cbd5e1; word-break: break-word; }
  .event.status { border-left-color: #38bdf8; }
  .event.target { border-left-color: #22c55e; }
  .event.action { border-left-color: #a78bfa; }
  .event.warning { border-left-color: #f59e0b; }
  .event.task { border-left-color: #f472b6; }

  /* 控制面板 */
  .ctrl-grid { display: grid; grid-template-columns: repeat(6, minmax(0, 1fr)); gap: 6px 8px; }
  .ctrl-grid .span-2 { grid-column: span 2; }
  .ctrl-grid .span-3 { grid-column: span 3; }
  .ctrl-grid .span-6 { grid-column: span 6; }
  .form-group { margin-bottom: 0; min-width: 0; }
  .form-group label { display: block; font-size: 10.5px; color: var(--muted); margin-bottom: 3px; white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
  .form-control {
    width: 100%; padding: 5px 8px; border-radius: 7px;
    background: #0b1220; border: 1px solid #22314d; color: var(--text);
    font-size: 12px; outline: none;
  }
  .form-control:focus { border-color: var(--accent); box-shadow: 0 0 0 2px rgba(56, 189, 248, 0.15); }
  .btn {
    cursor: pointer; border: 1px solid transparent; border-radius: 7px;
    padding: 7px 11px; font-size: 12px; font-weight: 600; color: #e2e8f0;
    background: #1e293b; transition: all 0.18s ease;
  }
  .btn:hover:not(:disabled) { background: #27364e; transform: translateY(-1px); }
  .btn:disabled { opacity: 0.38; cursor: not-allowed; transform: none; }
  .btn-primary { background: #0369a1; border-color: #0284c7; }
  .btn-primary:hover:not(:disabled) { background: #075985; }
  .btn-success { background: #15803d; border-color: #16a34a; }
  .btn-success:hover:not(:disabled) { background: #166534; }
  .btn-danger { background: #b91c1c; border-color: #dc2626; }
  .btn-danger:hover:not(:disabled) { background: #991b1b; }
  .btn-sm { padding: 6px 10px; font-size: 11.5px; }
  .task-actions { display: flex; gap: 8px; margin-top: 8px; }
  .task-actions .btn { flex: 1; padding: 8px; font-size: 13px; }

  /* 体检 */
  .health-grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(150px, 1fr)); gap: 7px; }
  .health-item {
    background: rgba(2, 6, 23, 0.5); border: 1px solid #1e293b; border-radius: 8px;
    padding: 8px 10px; display: flex; flex-direction: column; gap: 3px; min-width: 0;
  }
  .health-item .h-name { font-size: 11px; color: var(--muted); white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
  .health-item .h-val { font-size: 12px; font-weight: 600; display: flex; align-items: center; gap: 6px; }
  .health-item .h-dot { width: 7px; height: 7px; border-radius: 50%; background: #475569; flex: 0 0 auto; }
  .health-item.online .h-dot { background: var(--green); box-shadow: 0 0 7px rgba(34, 197, 94, 0.6); }
  .health-item.offline .h-dot { background: var(--red); }
  .health-item.unknown .h-dot { background: var(--amber); }

  /* 选项卡面板 */
  .tab-card { flex: 1 1 auto; min-height: 0; display: flex; flex-direction: column; padding: 8px 10px 9px; }
  .tabbar { display: flex; gap: 4px; flex: 0 0 auto; margin-bottom: 7px; }
  .tab-btn {
    flex: 1 1 0; min-width: 0; padding: 5px 3px; border-radius: 6px;
    border: 1px solid var(--border); background: #0b1220;
    color: var(--muted); font-size: 11px; font-weight: 600; cursor: pointer;
    transition: all 0.18s ease; white-space: nowrap;
  }
  .tab-btn:hover { color: #cbd5e1; border-color: #3b82f6; }
  .tab-btn.active { color: #7dd3fc; border-color: var(--accent); background: rgba(56, 189, 248, 0.14); }
  .tab-panels { flex: 1 1 auto; min-height: 0; }
  .tab-panel { display: none; height: 100%; min-height: 0; flex-direction: column; }
  .tab-panel.active { display: flex; }
  .panel-head { display: flex; justify-content: space-between; align-items: center; gap: 8px; font-size: 10.5px; color: var(--muted); margin-bottom: 5px; flex: 0 0 auto; }
  .panel-head label { cursor: pointer; white-space: nowrap; }
  .panel-actions { display: flex; align-items: center; gap: 8px; }
  .btn-mini {
    cursor: pointer; padding: 2px 8px; border-radius: 5px;
    border: 1px solid var(--border); background: #0b1220;
    color: var(--muted); font-size: 10.5px; font-weight: 600;
    transition: all 0.18s ease;
  }
  .btn-mini:hover { color: #fca5a5; border-color: rgba(239, 68, 68, 0.55); }
  .chart-panel { overflow-y: auto; }

  /* 日志与微调 */
  .terminal {
    flex: 1 1 auto; min-height: 0; overflow-y: auto; padding: 6px 9px;
    background: #040912; border: 1px solid #1a2740; border-radius: 8px;
    font-family: ui-monospace, Consolas, monospace; font-size: 11px; line-height: 1.5;
  }
  .log-line { display: flex; gap: 6px; border-bottom: 1px solid rgba(30, 41, 59, 0.35); padding: 1px 0; }
  .log-time { color: #526581; flex: 0 0 auto; }
  .log-level { flex: 0 0 auto; min-width: 42px; }
  .log-msg { color: #b6c7de; word-break: break-word; }
  .log-INFO .log-level { color: #38bdf8; }
  .log-DEBUG .log-level { color: #64748b; }
  .log-WARNING .log-level { color: #fbbf24; }
  .log-ERROR .log-level, .log-CRITICAL .log-level { color: #f87171; }
  .log-WARNING .log-msg { color: #fde68a; }
  .log-ERROR .log-msg, .log-CRITICAL .log-msg { color: #fca5a5; }
  .jog-panel { overflow-y: auto; }
  .jog-grid { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 7px; }
  .jog-grid .btn { padding: 8px 6px; }
  .jog-grid .jog-wide { grid-column: 1 / -1; }
  .jog-status {
    margin-top: 8px; padding: 7px 9px; border-radius: 7px;
    background: rgba(2, 6, 23, 0.55); border: 1px solid #1e293b;
    color: var(--muted); font-size: 11.5px; min-height: 34px;
  }
  .jog-status.busy { color: #fbbf24; border-color: rgba(245, 158, 11, 0.45); }
  .hint { font-size: 10.5px; color: #64748b; margin-top: 6px; line-height: 1.5; }

  /* Toast */
  #toasts { position: fixed; right: 16px; bottom: 16px; display: flex; flex-direction: column; gap: 8px; z-index: 99; max-width: 360px; }
  .toast {
    padding: 10px 13px; border-radius: 8px; font-size: 12.5px;
    background: rgba(15, 23, 42, 0.96); border: 1px solid #38bdf8;
    color: #e0f2fe; box-shadow: 0 12px 34px rgba(0, 0, 0, 0.45);
    animation: toastIn 0.2s ease;
  }
  .toast.warn { border-color: #f59e0b; color: #fef3c7; }
  .toast.error { border-color: #ef4444; color: #fee2e2; }
  @keyframes toastIn { from { opacity: 0; transform: translateY(8px); } to { opacity: 1; transform: none; } }

  @media (max-width: 1500px) {
    .metrics { grid-template-columns: repeat(4, minmax(0, 1fr)); }
    .sub { display: none; }
    h1 { font-size: 15px; }
  }
  @media (max-height: 820px) {
    body { padding: 8px 10px; }
    .app, .workspace, .left-col, .right-col { gap: 8px; }
    .metric-sub { display: none; }
    .stage-desc { display: none; }
    .hint { display: none; }
    .gauge-row { margin-bottom: 6px; }
    .card-head { margin-bottom: 6px; }
    .task-actions .btn { padding: 7px; }
    .logo { width: 34px; height: 34px; }
  }
  @media (max-width: 1180px), (max-height: 640px) {
    html, body { height: auto; overflow: auto; }
    .app { height: auto; }
    .topbar { flex-wrap: wrap; }
    .workspace { display: flex; flex-direction: column; }
    .video-wrap { flex: none; aspect-ratio: 16 / 9; }
    .metrics { grid-template-columns: repeat(4, minmax(0, 1fr)); }
    .tab-card { min-height: 320px; }
  }
  @media (max-width: 720px) {
    body { padding: 8px; }
    .metrics { grid-template-columns: repeat(2, minmax(0, 1fr)); }
    .stage-title { font-size: 15px; }
    .timeline::before { display: none; }
    .step span { font-size: 10px; }
    .telem-grid { grid-template-columns: 1fr; }
    .mini-grid { grid-template-columns: 1fr; }
    .top-actions { flex-wrap: wrap; }
  }
</style>
</head>
<body>
<div class="app">
  <header class="topbar">
    <div class="brand">
      <div class="logo">M20S</div>
      <div>
        <h1>目标逼近 · 实时可视化与控制</h1>
        <div class="sub">板1 算法服务 :35003 &nbsp;|&nbsp; 底盘 10.21.33.103:30003 &nbsp;|&nbsp; 深度相机 ROS2 + 三路海康 RTSP</div>
      </div>
    </div>
    <div class="top-actions">
      <span class="badge" id="state-badge">连接中...</span>
      <span class="badge" id="run-badge">待机</span>
      <span class="badge" id="chassis-badge">底盘 --</span>
      <span class="badge" id="link-badge"><span class="live-dot" id="live-dot"></span> 实时</span>
      <label class="badge" style="cursor:pointer;"><input type="checkbox" id="auto-live" checked style="margin-right:4px;"> 实时刷新</label>
      <label class="badge" style="cursor:pointer;"><input type="checkbox" id="overlay-toggle" checked style="margin-right:4px;"> 视频标注</label>
    </div>
  </header>

  <main class="workspace">
    <div class="left-col">
      <!-- 状态机 -->
      <section class="card stage-card">
        <div class="stage-head">
          <div>
            <div class="stage-title" id="stage-title">正在读取状态...</div>
            <div class="stage-desc" id="stage-desc">等待算法服务返回任务状态</div>
          </div>
          <div class="stage-meta">任务 <span id="task-id">-</span> &nbsp;·&nbsp; <span id="task-clock">--:--:--</span></div>
        </div>
        <div class="timeline" id="timeline">
          <div class="step" data-stage="0"><span>待机</span></div>
          <div class="step" data-stage="1"><span>全局搜寻</span></div>
          <div class="step" data-stage="2"><span>目标锁定</span></div>
          <div class="step" data-stage="3"><span>局部逼近</span></div>
          <div class="step" data-stage="4"><span>任务结束</span></div>
        </div>
      </section>

      <!-- 实时画面 -->
      <section class="card video-card">
        <div class="card-head">
          <h2>实时画面 · 过程标注</h2>
          <div class="cam-tabs">
            <button class="cam-tab active" data-cam="rgbd" onclick="setCam('rgbd', this)">深度相机<span class="dot" id="dot-rgbd"></span></button>
            <button class="cam-tab" data-cam="front" onclick="setCam('front', this)">前视 64<span class="dot" id="dot-front"></span></button>
            <button class="cam-tab" data-cam="left" onclick="setCam('left', this)">左视 74<span class="dot" id="dot-left"></span></button>
            <button class="cam-tab" data-cam="right" onclick="setCam('right', this)">右视 73<span class="dot" id="dot-right"></span></button>
          </div>
        </div>
        <div class="video-wrap">
          <img id="live-img" alt="实时视频流">
          <div class="video-empty" id="video-empty">正在连接实时视频流...</div>
          <div class="video-tag" id="video-tag">深度 · --</div>
        </div>
        <div class="metrics">
          <div class="metric" id="metric-dist">
            <div class="metric-label">目标距离</div>
            <div class="metric-value" id="m-dist">--</div>
            <div class="metric-sub" id="m-dist-sub">期望 2.00 m</div>
          </div>
          <div class="metric" id="metric-yaw">
            <div class="metric-label">偏航误差</div>
            <div class="metric-value" id="m-yaw">--</div>
            <div class="metric-sub" id="m-yaw-sub">容差 ±15°</div>
          </div>
          <div class="metric">
            <div class="metric-label">AI 推理</div>
            <div class="metric-value" id="m-ai">--</div>
            <div class="metric-sub">单帧检测耗时</div>
          </div>
          <div class="metric">
            <div class="metric-label">图像帧龄</div>
            <div class="metric-value" id="m-frame">--</div>
            <div class="metric-sub">采集到处理延迟</div>
          </div>
          <div class="metric">
            <div class="metric-label">闭环周期</div>
            <div class="metric-value" id="m-loop">--</div>
            <div class="metric-sub">单次控制迭代</div>
          </div>
          <div class="metric">
            <div class="metric-label">当前动作</div>
            <div class="metric-value" id="m-action">--</div>
            <div class="metric-sub" id="m-action-sub">底盘执行状态</div>
          </div>
          <div class="metric">
            <div class="metric-label">广角扫描</div>
            <div class="metric-value" id="m-scan">--</div>
            <div class="metric-sub" id="m-scan-sub">前 / 左 / 右</div>
          </div>
          <div class="metric">
            <div class="metric-label">期望距离</div>
            <div class="metric-value" id="m-target">--</div>
            <div class="metric-sub" id="m-target-sub">停止阈值</div>
          </div>
        </div>
      </section>
    </div>

    <aside class="right-col">
      <!-- 任务控制：始终位于首屏右侧顶部 -->
      <section class="card control-card">
        <div class="card-head"><h2>任务控制</h2><span class="muted">运行中锁定启动</span></div>
        <div class="ctrl-grid">
          <div class="form-group span-3">
            <label>任务运行模式</label>
            <select class="form-control" id="task-type">
              <option value="1" selected>全流程（全局搜寻 + 局部逼近）</option>
              <option value="2">仅局部逼近（RGBD 直接闭环）</option>
            </select>
          </div>
          <div class="form-group span-3">
            <label>AI 检测服务（板2）</label>
            <select class="form-control" id="detector-url" onchange="onDetectorChange(this.value)">
              <option value="http://10.21.33.205:8050/v1/infer" selected>8050 · YOLOv8 行人</option>
              <option value="http://10.21.33.205:8010/v1/infer">8010 · YOLOv11 多目标</option>
              <option value="http://10.21.33.205:8040/v1/infer">8040 · 安全帽 / 工服</option>
              <option value="http://10.21.33.205:8053/v1/infer">8053 · 车辆 / 车牌</option>
              <option value="custom">自定义地址</option>
            </select>
          </div>
          <div class="form-group span-6" id="custom-url-group" style="display:none;">
            <label>自定义推理地址</label>
            <input type="text" class="form-control" id="custom-detector-url" value="http://10.21.33.205:8050/v1/infer">
          </div>
          <div class="form-group span-2">
            <label>关注类别</label>
            <input type="text" class="form-control" id="target-labels" value="person">
          </div>
          <div class="form-group span-2">
            <label>置信度阈值</label>
            <input type="number" step="0.05" min="0.05" max="0.95" class="form-control" id="target-conf" value="0.35">
          </div>
          <div class="form-group span-2">
            <label>期望停止距离 (m)</label>
            <input type="number" step="0.1" min="0.5" class="form-control" id="expect-distance" value="2.0">
          </div>
        </div>
        <div class="task-actions">
          <button class="btn btn-success" id="btn-start" onclick="startTask()">启动逼近任务</button>
          <button class="btn btn-danger" id="btn-stop" onclick="stopTask()">中止当前任务</button>
        </div>
      </section>

      <!-- 闭环决策 -->
      <section class="card vision-card">
        <div class="card-head">
          <h2>视觉闭环决策</h2>
          <span class="pill" id="lock-pill">未锁定</span>
        </div>

        <div class="gauge-row">
          <div class="gauge-head"><span>距离闭环</span><b id="g-dist-text">--</b></div>
          <div class="gauge">
            <div class="gauge-band" id="g-dist-band"></div>
            <div class="gauge-fill" id="g-dist-fill"></div>
            <div class="gauge-marker" id="g-dist-marker"></div>
          </div>
          <div class="gauge-scale"><span>0 m</span><span id="g-dist-target">目标 2.00 ± 0.40 m</span><span>5 m+</span></div>
        </div>

        <div class="gauge-row">
          <div class="gauge-head"><span>偏航对齐</span><b id="g-yaw-text">--</b></div>
          <div class="gauge">
            <div class="gauge-band" id="g-yaw-band"></div>
            <div class="gauge-fill yaw" id="g-yaw-fill"></div>
            <div class="gauge-marker" id="g-yaw-marker"></div>
          </div>
          <div class="gauge-scale"><span>-90°</span><span id="g-yaw-target">容差 ± 15°</span><span>+90°</span></div>
        </div>

        <div class="mini-grid">
          <div class="lost-box" id="lost-box">
            <div class="gauge-head" style="margin-bottom:4px;"><span id="lost-text">等待视觉锁定</span><b id="lost-value">--</b></div>
            <div class="bar"><div class="bar-fill" id="lost-fill"></div></div>
          </div>
          <div class="action-box">
            <div class="gauge-head" style="margin-bottom:4px;"><span>底盘动作进度</span><b id="action-percent">--</b></div>
            <div class="bar"><div class="bar-fill action" id="action-fill"></div></div>
            <div class="muted" id="action-label" style="margin-top:4px;">无进行中动作</div>
          </div>
        </div>

        <div class="scan-box" id="scan-box">全局扫描：待机</div>
      </section>

      <!-- 次级信息：选项卡内部滚动，页面本身不滚动 -->
      <section class="card tab-card">
        <div class="tabbar">
          <button class="tab-btn active" data-tab="logs" onclick="switchTab('logs')">运行日志</button>
          <button class="tab-btn" data-tab="events" onclick="switchTab('events')">事件</button>
          <button class="tab-btn" data-tab="charts" onclick="switchTab('charts')">曲线</button>
          <button class="tab-btn" data-tab="telem" onclick="switchTab('telem')">遥测</button>
          <button class="tab-btn" data-tab="health" onclick="switchTab('health')">体检</button>
          <button class="tab-btn" data-tab="jog" onclick="switchTab('jog')">微调</button>
        </div>
        <div class="tab-panels">
          <div class="tab-panel active" id="panel-logs">
            <div class="panel-head">
              <span>实时日志 · 每 2 秒增量拉取</span>
              <span class="panel-actions">
                <label><input type="checkbox" id="log-follow" checked style="margin-right:3px;">自动滚动</label>
                <button class="btn-mini" onclick="clearLogs()">清空</button>
              </span>
            </div>
            <div class="terminal" id="terminal"></div>
          </div>

          <div class="tab-panel" id="panel-events">
            <div class="panel-head">
              <span>过程事件流</span>
              <span class="panel-actions">
                <span id="event-count">0 条</span>
                <button class="btn-mini" onclick="clearEvents()">清空</button>
              </span>
            </div>
            <div class="event-feed" id="event-feed"></div>
          </div>

          <div class="tab-panel chart-panel" id="panel-charts">
            <div class="panel-head">
              <span>闭环过程曲线</span>
              <span style="display:flex;gap:10px;">
                <span><i style="display:inline-block;width:9px;height:3px;border-radius:2px;background:#38bdf8;margin-right:4px;vertical-align:middle;"></i>距离</span>
                <span><i style="display:inline-block;width:9px;height:3px;border-radius:2px;background:#22c55e;margin-right:4px;vertical-align:middle;"></i>容差带</span>
              </span>
            </div>
            <div class="chart-title"><span>目标距离 (m)</span><span id="chart-dist-last">--</span></div>
            <canvas id="chart-dist" data-height="170"></canvas>
            <div class="chart-title" style="margin-top:8px;"><span>偏航误差 (deg)</span><span id="chart-yaw-last">--</span></div>
            <canvas id="chart-yaw" data-height="140"></canvas>
          </div>

          <div class="tab-panel chart-panel" id="panel-telem">
            <div class="panel-head"><span>底盘遥测</span><span id="telem-age">--</span></div>
            <div class="telem-grid">
              <div><span>连接</span><b id="t-online">--</b></div>
              <div><span>高度</span><b id="t-height">--</b></div>
              <div><span>运动态</span><b id="t-motion">--</b></div>
              <div><span>步态</span><b id="t-gait">--</b></div>
              <div><span>使用模式</span><b id="t-mode">--</b></div>
              <div><span>偏航角</span><b id="t-yaw">--</b></div>
              <div><span>线速度 X</span><b id="t-vx">--</b></div>
              <div><span>遥测年龄</span><b id="t-update">--</b></div>
            </div>
          </div>

          <div class="tab-panel chart-panel" id="panel-health">
            <div class="panel-head"><span>全链路连通性体检</span><span id="overview-time">--</span></div>
            <div class="health-grid" id="health-grid">
              <div class="health-item unknown"><div class="h-name">探测中</div><div class="h-val"><span class="h-dot"></span>--</div></div>
            </div>
            <div class="hint">体检结果缓存 4 秒，并行探测 AI 服务、海康 554 端口与底盘链路，避免阻塞实时接口。</div>
          </div>

          <div class="tab-panel chart-panel" id="panel-jog">
            <div class="panel-head"><span>底盘手动微调</span><span>异步下发</span></div>
            <div class="jog-grid">
              <button class="btn btn-sm jog-manual" onclick="sendJog('stand')">站立</button>
              <button class="btn btn-sm btn-primary" onclick="sendJog('mode_assist')">辅助模式</button>
              <button class="btn btn-sm" onclick="sendJog('mode_regular')">常规模式</button>
              <button class="btn btn-sm jog-manual" onclick="sendJog('lie_down')">趴下</button>
              <button class="btn btn-sm btn-danger jog-wide" onclick="sendJog('cancel')">急停 / 取消</button>
              <button class="btn btn-sm jog-manual" onclick="sendJog('turn', 15)">左转 15°</button>
              <button class="btn btn-sm jog-manual" onclick="sendJog('turn', -15)">右转 15°</button>
              <button class="btn btn-sm jog-manual" onclick="sendJog('turn', 18)">左转 18°</button>
              <button class="btn btn-sm jog-manual" onclick="sendJog('turn', -18)">右转 18°</button>
              <button class="btn btn-sm jog-manual" onclick="sendJog('turn', 45)">左转 45°</button>
              <button class="btn btn-sm jog-manual" onclick="sendJog('turn', -45)">右转 45°</button>
              <button class="btn btn-sm jog-manual" onclick="sendJog('turn', 180)">左转 180°</button>
              <button class="btn btn-sm jog-manual" onclick="sendJog('turn', -180)">右转 180°</button>
              <button class="btn btn-sm jog-manual" onclick="sendJog('move', 0.5)">前进 0.5m</button>
              <button class="btn btn-sm jog-manual" onclick="sendJog('move', -0.5)">后退 0.5m</button>
            </div>
            <div class="jog-status" id="jog-status">空闲</div>
            <div class="hint">辅助模式仅由算法任务自动占用：任务启动时切换一次，任务结束/中止/急停后自动恢复常规模式，日常手柄操控不受影响。任务运行中会锁定旋转/位移/站立类手动动作。</div>
          </div>
        </div>
      </section>
    </aside>
  </main>
</div>

<div id="toasts"></div>

<script>
(function () {
  "use strict";

  var S = {
    cam: "rgbd",
    history: [],
    live: null,
    autoLive: true,
    liveTimer: null,
    logTimer: null,
    overviewTimer: null,
    lastLogSeq: 0,
    logGeneration: 0,
    streamRetry: null,
    lastStreamRestart: 0,
    jogBusy: false
  };

  var MOTION_STATE = {
    0: "空闲 / 趴卧",
    1: "站立中",
    2: "过渡中",
    4: "趴下",
    17: "强化学习运控"
  };
  var USAGE_MODE = { 0: "常规", 1: "导航", 2: "辅助" };
  var LEVEL_LABEL = {
    status: "状态", target: "目标", warning: "警告", action: "动作",
    task: "任务", info: "信息", DEBUG: "调试", INFO: "信息",
    WARNING: "警告", ERROR: "错误"
  };
  var CAM_LABEL = { rgbd: "深度", front: "前视", left: "左视", right: "右视" };
  var ACTION_LABEL = { turn: "旋转对齐", move: "直线位移" };

  function camLabel(key) {
    var name = String(key || "").toLowerCase();
    return CAM_LABEL[name] || String(key || "").toUpperCase();
  }

  function $(id) { return document.getElementById(id); }

  function clamp(value, low, high) {
    return Math.min(high, Math.max(low, value));
  }

  function toNum(value) {
    var number = Number(value);
    return Number.isFinite(number) ? number : null;
  }

  function pct(value, range) {
    if (!range || range <= 0) return "0%";
    return clamp(value / range * 100, 0, 100).toFixed(2) + "%";
  }

  function signed(value, digits) {
    var number = toNum(value);
    if (number === null) return "--";
    return (number >= 0 ? "+" : "") + number.toFixed(digits);
  }

  function hexToRgba(hex, alpha) {
    if (!hex || hex.charAt(0) !== "#" || hex.length < 7) {
      return "rgba(56, 189, 248, " + alpha + ")";
    }
    var r = parseInt(hex.slice(1, 3), 16);
    var g = parseInt(hex.slice(3, 5), 16);
    var b = parseInt(hex.slice(5, 7), 16);
    return "rgba(" + r + ", " + g + ", " + b + ", " + alpha + ")";
  }

  function toast(message, type) {
    var box = $("toasts");
    var item = document.createElement("div");
    item.className = "toast" + (type ? " " + type : "");
    item.textContent = message;
    box.appendChild(item);
    setTimeout(function () {
      item.style.opacity = "0";
      item.style.transition = "opacity 0.25s";
      setTimeout(function () { item.remove(); }, 260);
    }, 4200);
  }

  function setLink(online) {
    var badge = $("link-badge");
    var dot = $("live-dot");
    badge.style.color = online ? "#86efac" : "#fca5a5";
    badge.style.borderColor = online ? "rgba(34,197,94,0.55)" : "rgba(239,68,68,0.55)";
    badge.style.background = online ? "rgba(34,197,94,0.12)" : "rgba(239,68,68,0.12)";
    dot.className = "live-dot" + (online ? "" : " off");
    badge.childNodes[1].textContent = online ? " 实时" : " 掉线";
  }

  function setMetric(metricId, value, sub, state) {
    var box = $(metricId);
    var valueEl = box.querySelector(".metric-value");
    var subEl = box.querySelector(".metric-sub");
    valueEl.textContent = value;
    if (sub !== undefined && sub !== null) subEl.textContent = sub;
    box.classList.remove("good", "warn", "bad");
    if (state === "good") box.classList.add("good");
    if (state === "warn") box.classList.add("warn");
    if (state === "bad") box.classList.add("bad");
  }

  function setDot(id, online) {
    var el = $(id);
    if (!el) return;
    el.className = "dot" + (online ? " on" : "");
  }

  function renderTask(task) {
    var code = String(task.status === undefined || task.status === null ? "0" : task.status);
    var meta = task.meta || {};
    var color = meta.color || "#38bdf8";
    var badge = $("state-badge");
    badge.textContent = "状态 " + code + " · " + (meta.label || "未知");
    badge.style.color = color;
    badge.style.borderColor = color;
    badge.style.background = hexToRgba(color, 0.12);

    var title = $("stage-title");
    title.textContent = meta.label || "未知状态";
    title.style.color = color;
    $("stage-desc").textContent = meta.desc || "";
    $("task-id").textContent = task.task_id || "-";

    var running = !!task.is_running;
    var runBadge = $("run-badge");
    runBadge.textContent = running ? "任务运行中" : "待机";
    runBadge.className = "badge " + (running ? "pill-run" : "");
    $("btn-start").disabled = running;
    $("btn-stop").disabled = !running;

    var stage = Number(meta.stage === undefined ? 0 : meta.stage);
    var finalCodes = { "-1": 1, "3": 1, "6": 1, "7": 1, "8": 1 };
    var isFinal = !!finalCodes[code];
    document.querySelectorAll(".step").forEach(function (el) {
      var step = Number(el.dataset.stage);
      el.classList.remove("active", "done", "error", "success");
      if (step < stage) el.classList.add("done");
      if (step === stage) el.classList.add("active");
      if (isFinal && step === stage) {
        if (code === "6") el.classList.add("success");
        else el.classList.add("error");
      }
    });
  }

  function renderVision(runtime, thresholds) {
    var vision = runtime.vision || {};
    var work = runtime.work || {};
    var action = runtime.action || {};
    var scan = runtime.scan || {};

    var target = toNum(vision.distance_target_m);
    if (target === null) target = toNum(thresholds.expect_distance_m);
    if (target === null) target = 2.0;
    var distTol = toNum(thresholds.distance_tolerance_m);
    if (distTol === null) distTol = 0.4;
    var angleTol = toNum(thresholds.angle_tolerance_deg);
    if (angleTol === null) angleTol = 15;
    var lostTimeout = toNum(thresholds.lost_timeout_sec);
    if (lostTimeout === null) lostTimeout = 180;

    var visible = !!vision.visible;
    var dist = visible ? toNum(vision.distance_m) : null;
    var yaw = visible ? toNum(vision.yaw_error_deg) : null;

    var distSource = visible && vision.distance_source ? String(vision.distance_source) : "";
    var qualityText = vision.quality_ok === true ? "已校验" : (vision.quality_ok === false ? "未通过" : "");
    var confirm = toNum(vision.confirm_frames);
    var confirmNeed = toNum(vision.confirm_required);
    var confirmText = (confirm !== null && confirmNeed !== null && confirmNeed > 0)
      ? "确认 " + confirm + "/" + confirmNeed : "";
    var distSubParts = ["期望 " + target.toFixed(2) + " m"];
    if (distSource) distSubParts.push(distSource);
    if (qualityText) distSubParts.push(qualityText);
    if (confirmText) distSubParts.push(confirmText);
    $("m-dist-sub").textContent = distSubParts.join(" · ");
    $("m-yaw-sub").textContent = "容差 ±" + angleTol.toFixed(0) + "°";
    $("m-target").textContent = target.toFixed(2) + " m";
    $("m-target-sub").textContent = "容差 ±" + distTol.toFixed(2) + " m";

    setMetric("metric-dist", dist !== null ? dist.toFixed(2) + " m" : "--",
      "期望 " + target.toFixed(2) + " m",
      dist === null ? "warn" : (Math.abs(dist - target) <= distTol ? "good" : "warn"));
    setMetric("metric-yaw", yaw !== null ? signed(yaw, 1) + "°" : "--",
      "容差 ±" + angleTol.toFixed(0) + "°",
      yaw === null ? "warn" : (Math.abs(yaw) <= angleTol ? "good" : "warn"));

    $("m-ai").textContent = work.ai_ms !== null && work.ai_ms !== undefined ? Math.round(work.ai_ms) + " ms" : "--";
    $("m-frame").textContent = vision.frame_age_ms !== null && vision.frame_age_ms !== undefined ? Math.round(vision.frame_age_ms) + " ms" : "--";
    $("m-loop").textContent = work.loop_ms !== null && work.loop_ms !== undefined ? Math.round(work.loop_ms) + " ms" : "--";

    if (action.active) {
      $("m-action").textContent = action.name ? (ACTION_LABEL[action.name] || action.name) : "执行中";
      $("m-action-sub").textContent = "进度 " + Math.round((action.progress || 0) * 100) + "%";
    } else if (action.label) {
      $("m-action").textContent = "空闲";
      $("m-action-sub").textContent = "最近：" + action.label;
    } else {
      $("m-action").textContent = "空闲";
      $("m-action-sub").textContent = "底盘无动作";
    }

    var scanNow = toNum(runtime.now) || 0;
    var scanAge = scanNow - (toNum(scan.updated_at) || 0);
    var scanFresh = !!scan.camera && scanAge >= 0 && scanAge < 6;
    if (scanFresh) {
      $("m-scan").textContent = camLabel(scan.camera);
      $("m-scan-sub").textContent = "第 " + (scan.index || 0) + "/" + (scan.total || 0) + " 路 · " +
        (scan.hit ? "命中" : "未命中") + " · " + (scan.detect_ms !== null && scan.detect_ms !== undefined ? Math.round(scan.detect_ms) + "ms" : "--");
    } else {
      $("m-scan").textContent = scan.camera ? "待机" : "--";
      $("m-scan-sub").textContent = scan.camera ? "扫描数据已过期" : "前 / 左 / 右";
    }

    var lockPill = $("lock-pill");
    if (visible) {
      lockPill.textContent = "目标锁定";
      lockPill.className = "pill pill-run";
      lockPill.style.color = "#4ade80";
      lockPill.style.borderColor = "rgba(34,197,94,0.6)";
      lockPill.style.background = "rgba(34,197,94,0.12)";
    } else {
      lockPill.textContent = "未锁定";
      lockPill.className = "pill";
      lockPill.style.color = "";
      lockPill.style.borderColor = "";
      lockPill.style.background = "";
    }

    var distMax = Math.max(4.0, target + distTol + 1.2, (dist !== null ? dist : 0) + 0.8);
    var distFill = $("g-dist-fill");
    distFill.style.width = dist !== null ? pct(dist, distMax) : "0%";
    $("g-dist-band").style.left = pct(target - distTol, distMax);
    $("g-dist-band").style.width = pct(distTol * 2, distMax);
    var distMarker = $("g-dist-marker");
    distMarker.style.left = dist !== null ? pct(dist, distMax) : "0%";
    distMarker.style.display = dist !== null ? "block" : "none";
    $("g-dist-text").textContent = dist !== null
      ? dist.toFixed(2) + " m / " + target.toFixed(2) + " m" + (distSource ? " · " + distSource : "")
      : "-- / " + target.toFixed(2) + " m";
    $("g-dist-target").textContent = "目标 " + target.toFixed(2) + " ± " + distTol.toFixed(2) + " m" +
      (qualityText ? " · " + qualityText : "");

    var yawPercent = yaw !== null ? clamp((yaw + 90) / 180 * 100, 0, 100) : 50;
    var yawFill = $("g-yaw-fill");
    yawFill.style.left = Math.min(50, yawPercent).toFixed(2) + "%";
    yawFill.style.width = (yaw !== null ? Math.abs(yawPercent - 50) : 0).toFixed(2) + "%";
    $("g-yaw-band").style.left = ((90 - angleTol) / 180 * 100).toFixed(2) + "%";
    $("g-yaw-band").style.width = (angleTol / 90 * 100).toFixed(2) + "%";
    var yawMarker = $("g-yaw-marker");
    yawMarker.style.left = yaw !== null ? yawPercent.toFixed(2) + "%" : "50%";
    yawMarker.style.display = yaw !== null ? "block" : "none";
    $("g-yaw-text").textContent = yaw !== null ? signed(yaw, 1) + "°" : "--";
    $("g-yaw-target").textContent = "容差 ± " + angleTol.toFixed(0) + "°";

    var lostBox = $("lost-box");
    var lostFill = $("lost-fill");
    lostBox.classList.remove("success", "danger");
    lostFill.classList.remove("success", "warn", "danger");
    var lostSec = toNum(work.lost_sec) || 0;
    if (visible) {
      lostBox.classList.add("success");
      lostFill.classList.add("success");
      lostFill.style.width = "100%";
      $("lost-text").textContent = "目标锁定，闭环推进中";
      $("lost-value").textContent = "LOCKED";
    } else if (lostSec > 0) {
      lostBox.classList.add("danger");
      lostFill.classList.add("danger");
      lostFill.style.width = pct(lostSec, lostTimeout);
      $("lost-text").textContent = "目标丢失，重新捕获倒计时";
      $("lost-value").textContent = lostSec.toFixed(1) + " / " + lostTimeout.toFixed(0) + " s";
    } else {
      lostFill.style.width = "0%";
      $("lost-text").textContent = "等待视觉锁定";
      $("lost-value").textContent = "--";
    }

    var actionFill = $("action-fill");
    if (action.active) {
      actionFill.style.width = pct(action.progress || 0, 1);
      $("action-percent").textContent = Math.round((action.progress || 0) * 100) + "%";
      $("action-label").textContent = action.label || "执行中";
    } else if (action.label) {
      actionFill.style.width = "100%";
      $("action-percent").textContent = "完成";
      $("action-label").textContent = "最近动作：" + action.label;
    } else {
      actionFill.style.width = "0%";
      $("action-percent").textContent = "--";
      $("action-label").textContent = "无进行中动作";
    }

    var scanBox = $("scan-box");
    if (scanFresh) {
      scanBox.textContent = "全局扫描：" + camLabel(scan.camera) +
        " · 第 " + (scan.index || 0) + "/" + (scan.total || 0) + " 路 · " +
        (scan.hit ? "命中目标" : "未命中") +
        (scan.detect_ms !== null && scan.detect_ms !== undefined ? " · " + Math.round(scan.detect_ms) + " ms" : "");
      scanBox.classList.add("active");
    } else {
      scanBox.textContent = "全局扫描：待机";
      scanBox.classList.remove("active");
    }
  }

  function renderChassis(chassis) {
    var telemetry = chassis || {};
    var online = !!telemetry.is_online && !telemetry.stale;
    var onlineEl = $("t-online");
    onlineEl.textContent = online ? "在线" : "离线";
    onlineEl.className = online ? "ok" : "bad";

    var height = toNum(telemetry.height);
    $("t-height").textContent = height !== null ? height.toFixed(2) + " m" : "--";

    var motion = toNum(telemetry.motion_state);
    $("t-motion").textContent = motion !== null ? (MOTION_STATE[motion] || ("状态 " + motion)) : "--";

    var gait = telemetry.gait;
    $("t-gait").textContent = gait !== undefined && gait !== null ? String(gait) : "--";

    var mode = toNum(telemetry.usage_mode);
    $("t-mode").textContent = mode !== null ? (USAGE_MODE[mode] || ("模式 " + mode)) : "--";
    $("t-mode").style.color = mode === 2 ? "#4ade80" : "";

    var yaw = toNum(telemetry.yaw);
    $("t-yaw").textContent = yaw !== null ? yaw.toFixed(1) + "°" : "--";

    var vx = toNum(telemetry.linear_x);
    $("t-vx").textContent = vx !== null ? vx.toFixed(2) + " m/s" : "--";

    var age = toNum(telemetry.telemetry_age_ms);
    var ageText = age !== null ? Math.round(age) + " ms" : "--";
    $("t-update").textContent = ageText;
    $("telem-age").textContent = telemetry.stale ? "遥测超时" : (ageText + " 前更新");
    $("telem-age").style.color = telemetry.stale ? "#f87171" : "";

    var chassisBadge = $("chassis-badge");
    var modeText = mode !== null ? (USAGE_MODE[mode] || ("模式" + mode)) : "--";
    chassisBadge.textContent = (online ? "底盘在线" : "底盘离线") + " · " + modeText + " · " +
      (yaw !== null ? yaw.toFixed(1) + "°" : "--");
    chassisBadge.style.color = online ? "#86efac" : "#fca5a5";
    chassisBadge.style.borderColor = online ? "rgba(34,197,94,0.55)" : "rgba(239,68,68,0.55)";
    chassisBadge.style.background = online ? "rgba(34,197,94,0.1)" : "rgba(239,68,68,0.1)";
  }

  function rgbdReady(rgbd) {
    var colorAge = toNum(rgbd.color_age_ms);
    var httpAge = toNum(rgbd.http_frame_age_ms);
    return (colorAge !== null && colorAge <= 3000) || (httpAge !== null && httpAge <= 3000);
  }

  function renderCameras(cameras, rgbd) {
    cameras = cameras || {};
    setDot("dot-rgbd", rgbdReady(rgbd));
    Object.keys(cameras).forEach(function (key) {
      var stream = cameras[key] ? cameras[key].stream : null;
      setDot("dot-" + key, !!(stream && stream.connected));
    });

    var label = camLabel(S.cam);
    var size = "--";
    var age = "--";
    if (S.cam === "rgbd") {
      var colorSize = rgbd.color_size;
      var depthSize = rgbd.depth_size;
      if (colorSize && colorSize.length >= 2) {
        size = colorSize[0] + "x" + colorSize[1];
        if (depthSize && depthSize.length >= 2) size += " / D " + depthSize[0] + "x" + depthSize[1];
      } else {
        var frameSize = rgbd.frame_size;
        if (frameSize && frameSize.length >= 2) size = frameSize[1] + "x" + frameSize[0];
      }
      var colorAge = toNum(rgbd.color_age_ms);
      var httpAge = toNum(rgbd.http_frame_age_ms);
      if (colorAge !== null) age = Math.round(colorAge) + "ms";
      else if (httpAge !== null) age = Math.round(httpAge) + "ms";
    } else if (cameras[S.cam] && cameras[S.cam].stream) {
      var stream = cameras[S.cam].stream;
      if (stream.frame_size && stream.frame_size.length >= 2) {
        size = stream.frame_size[1] + "x" + stream.frame_size[0];
      }
      if (stream.frame_age_ms !== null && stream.frame_age_ms !== undefined) {
        age = Math.round(stream.frame_age_ms) + "ms";
        if (stream.frame_age_ms > 3000 && Date.now() - S.lastStreamRestart > 12000) {
          S.lastStreamRestart = Date.now();
          restartStream();
        }
      }
    }
    $("video-tag").textContent = label + " · " + size + " · " + age;
  }

  function renderEvents(events) {
    var feed = $("event-feed");
    feed.textContent = "";
    var list = (events || []).slice(0, 60);
    list.forEach(function (event) {
      var row = document.createElement("div");
      row.className = "event " + (event.level || "info");

      var timeEl = document.createElement("span");
      timeEl.className = "event-time";
      timeEl.textContent = event.time || "";

      var levelEl = document.createElement("span");
      levelEl.className = "event-level";
      levelEl.textContent = LEVEL_LABEL[event.level] || event.level || "信息";

      var msgEl = document.createElement("span");
      msgEl.className = "event-msg";
      msgEl.textContent = event.msg || "";

      row.appendChild(timeEl);
      row.appendChild(levelEl);
      row.appendChild(msgEl);
      feed.appendChild(row);
    });
    $("event-count").textContent = list.length + " 条";
  }

  function renderJog(jog, taskRunning) {
    jog = jog || {};
    S.jogBusy = !!jog.busy;
    document.querySelectorAll(".jog-manual").forEach(function (button) {
      button.disabled = S.jogBusy || !!taskRunning;
    });
    var statusEl = $("jog-status");
    if (jog.busy) {
      statusEl.className = "jog-status busy";
      statusEl.textContent = "执行中：" + (jog.action || "") + " ...";
    } else if (jog.message) {
      statusEl.className = "jog-status";
      statusEl.textContent = jog.message;
    } else {
      statusEl.className = "jog-status";
      statusEl.textContent = taskRunning ? "任务运行中，手动位移已锁定" : "空闲";
    }
  }

  function drawChart(canvas, samples, options) {
    var cssW = canvas.clientWidth || 640;
    var cssH = Number(canvas.dataset.height || 170);
    var dpr = window.devicePixelRatio || 1;
    canvas.width = Math.max(1, Math.floor(cssW * dpr));
    canvas.height = Math.max(1, Math.floor(cssH * dpr));
    canvas.style.height = cssH + "px";
    var ctx = canvas.getContext("2d");
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, cssW, cssH);

    ctx.fillStyle = "#080e1a";
    ctx.fillRect(0, 0, cssW, cssH);

    var padL = 44, padR = 14, padT = 12, padB = 20;
    var plotW = Math.max(10, cssW - padL - padR);
    var plotH = Math.max(10, cssH - padT - padB);
    var minY = options.min;
    var maxY = options.max;
    if (maxY - minY < 0.001) maxY = minY + 1;

    function yFor(value) {
      return padT + plotH - (clamp(value, minY, maxY) - minY) / (maxY - minY) * plotH;
    }

    ctx.strokeStyle = "rgba(51, 65, 85, 0.45)";
    ctx.fillStyle = "#526581";
    ctx.font = "10px ui-monospace, Consolas, monospace";
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    for (var i = 0; i <= 4; i += 1) {
      var value = minY + (maxY - minY) * i / 4;
      var y = yFor(value);
      ctx.beginPath();
      ctx.moveTo(padL, y);
      ctx.lineTo(padL + plotW, y);
      ctx.stroke();
      ctx.fillText(value.toFixed(options.digits || 1), padL - 6, y);
    }

    if (options.target !== undefined && options.target !== null && options.band !== undefined) {
      var bandTop = yFor(options.target + options.band);
      var bandBottom = yFor(options.target - options.band);
      ctx.fillStyle = "rgba(34, 197, 94, 0.10)";
      ctx.fillRect(padL, Math.min(bandTop, bandBottom), plotW, Math.abs(bandBottom - bandTop));
      ctx.strokeStyle = "rgba(34, 197, 94, 0.55)";
      ctx.setLineDash([5, 4]);
      ctx.beginPath();
      ctx.moveTo(padL, yFor(options.target));
      ctx.lineTo(padL + plotW, yFor(options.target));
      ctx.stroke();
      ctx.setLineDash([]);
    }

    var points = (samples || []).filter(function (sample) {
      return toNum(sample[options.key]) !== null;
    }).slice(-260);

    if (points.length === 0) {
      ctx.fillStyle = "#475569";
      ctx.font = "12px sans-serif";
      ctx.textAlign = "center";
      ctx.fillText("暂无闭环数据", padL + plotW / 2, padT + plotH / 2);
      return;
    }

    var t0 = Number(points[0].t) || 0;
    var t1 = Number(points[points.length - 1].t) || t0 + 1;
    var span = Math.max(t1 - t0, 1);
    function xFor(t) {
      return padL + (Number(t) - t0) / span * plotW;
    }

    ctx.strokeStyle = options.color || "#38bdf8";
    ctx.lineWidth = 1.8;
    ctx.beginPath();
    var started = false;
    var previousT = null;
    points.forEach(function (sample) {
      var value = toNum(sample[options.key]);
      var t = Number(sample.t) || 0;
      if (previousT !== null && t - previousT > 2.0) {
        started = false;
      }
      var x = xFor(t);
      var y = yFor(value);
      if (!started) {
        ctx.moveTo(x, y);
        started = true;
      } else {
        ctx.lineTo(x, y);
      }
      previousT = t;
    });
    ctx.stroke();

    var last = points[points.length - 1];
    var lastValue = toNum(last[options.key]);
    var lastX = xFor(last.t);
    var lastY = yFor(lastValue);
    ctx.fillStyle = options.color || "#38bdf8";
    ctx.beginPath();
    ctx.arc(lastX, lastY, 3, 0, Math.PI * 2);
    ctx.fill();

    ctx.fillStyle = "#94a3b8";
    ctx.font = "10px ui-monospace, Consolas, monospace";
    ctx.textAlign = "right";
    ctx.fillText("-" + Math.round(span) + "s", padL + plotW, cssH - 7);
    ctx.textAlign = "left";
    ctx.fillText("现在", padL, cssH - 7);

    var display = lastValue.toFixed(options.digits || 1) + (options.unit || "");
    return display;
  }

  function drawCharts() {
    var samples = S.history || [];
    var thresholds = (S.live && S.live.thresholds) || {};
    var target = toNum(thresholds.expect_distance_m);
    if (target === null) target = 2.0;
    var band = toNum(thresholds.distance_tolerance_m);
    if (band === null) band = 0.4;
    var yawBand = toNum(thresholds.angle_tolerance_deg);
    if (yawBand === null) yawBand = 15;

    var maxDistance = target + 1.5;
    samples.forEach(function (sample) {
      var value = toNum(sample.distance);
      if (value !== null) maxDistance = Math.max(maxDistance, value + 0.3);
    });

    var distanceDisplay = drawChart($("chart-dist"), samples, {
      key: "distance",
      min: 0,
      max: Math.max(4, maxDistance),
      target: target,
      band: band,
      color: "#38bdf8",
      digits: 1,
      unit: " m"
    });
    $("chart-dist-last").textContent = distanceDisplay || "--";

    var yawDisplay = drawChart($("chart-yaw"), samples, {
      key: "yaw",
      min: -60,
      max: 60,
      target: 0,
      band: yawBand,
      color: "#a78bfa",
      digits: 0,
      unit: "°"
    });
    $("chart-yaw-last").textContent = yawDisplay || "--";
  }

  function renderLive(data) {
    S.live = data;
    var task = data.task || {};
    var runtime = data.runtime || {};
    var thresholds = data.thresholds || {};

    renderTask(task);
    renderVision(runtime, thresholds);
    renderChassis(data.chassis || {});
    renderCameras(data.cameras || {}, data.rgbd || {});
    renderEvents(runtime.events || []);
    renderJog(data.jog || {}, !!task.is_running);

    S.history = (runtime.history || []).slice(-260);
    drawCharts();

    $("task-clock").textContent = data.server_time || "--:--:--";
  }

  async function fetchLive() {
    try {
      var response = await fetch("/api/debug/live", { cache: "no-store" });
      if (!response.ok) throw new Error("HTTP " + response.status);
      var json = await response.json();
      if (json.code !== 0) throw new Error(json.message || "Invalid payload");
      renderLive(json.data || {});
      setLink(true);
    } catch (err) {
      setLink(false);
    }
  }

  function appendLogLine(log) {
    var box = $("terminal");
    var line = document.createElement("div");
    line.className = "log-line log-" + (log.level || "INFO");

    var timeEl = document.createElement("span");
    timeEl.className = "log-time";
    timeEl.textContent = "[" + (log.time || "") + "]";

    var levelEl = document.createElement("span");
    levelEl.className = "log-level";
    levelEl.textContent = LEVEL_LABEL[log.level] || log.level || "信息";

    var msgEl = document.createElement("span");
    msgEl.className = "log-msg";
    msgEl.textContent = log.msg || "";

    line.appendChild(timeEl);
    line.appendChild(levelEl);
    line.appendChild(msgEl);
    box.appendChild(line);

    while (box.childElementCount > 300) {
      box.removeChild(box.firstChild);
    }
    if ($("log-follow").checked) {
      box.scrollTop = box.scrollHeight;
    }
  }

  async function fetchLogs() {
    var generation = S.logGeneration;
    try {
      var response = await fetch("/api/debug/logs?since=" + S.lastLogSeq, { cache: "no-store" });
      if (!response.ok) return;
      var json = await response.json();
      if (json.code !== 0) return;
      // 清空动作发生后，丢弃清空前发出的旧请求，避免旧日志被重新填回
      if (generation !== S.logGeneration) return;
      (json.logs || []).forEach(appendLogLine);
      if (json.last_seq !== undefined) S.lastLogSeq = json.last_seq;
    } catch (err) {
      // 主链路掉线时静默，由 LIVE 指示灯提示
    }
  }

  async function clearLogs() {
    if (!window.confirm("清空调试台当前的运行日志？磁盘日志文件不受影响。")) return;
    try {
      var response = await fetch("/api/debug/logs/clear", { method: "POST" });
      var json = await response.json();
      if (json.code !== 0) throw new Error(json.message || "清空失败");
      S.logGeneration += 1;
      $("terminal").textContent = "";
      if (json.last_seq !== undefined) S.lastLogSeq = json.last_seq;
      toast(json.message || "日志已清空");
    } catch (err) {
      toast("清空日志失败：" + err.message, "error");
    }
  }

  async function clearEvents() {
    if (!window.confirm("清空当前过程事件流？不会中止任务，也不会影响闭环控制。")) return;
    try {
      var response = await fetch("/api/debug/events/clear", { method: "POST" });
      var json = await response.json();
      if (json.code !== 0) throw new Error(json.message || "清空失败");
      $("event-feed").textContent = "";
      $("event-count").textContent = "0 条";
      toast(json.message || "事件流已清空");
    } catch (err) {
      toast("清空事件失败：" + err.message, "error");
    }
  }

  function healthItem(name, online, value, state) {
    var item = document.createElement("div");
    item.className = "health-item " + state;
    var nameEl = document.createElement("div");
    nameEl.className = "h-name";
    nameEl.textContent = name;
    var valueEl = document.createElement("div");
    valueEl.className = "h-val";
    var dot = document.createElement("span");
    dot.className = "h-dot";
    var text = document.createElement("span");
    text.textContent = value;
    valueEl.appendChild(dot);
    valueEl.appendChild(text);
    item.appendChild(nameEl);
    item.appendChild(valueEl);
    return item;
  }

  function renderOverview(data) {
    var host = data.host_service || {};
    var chassis = data.chassis || {};
    var ai = data.ai_services || {};
    var cameras = data.cameras || {};
    var rgbd = data.rgbd_camera || {};
    var grid = $("health-grid");
    grid.textContent = "";

    grid.appendChild(healthItem(
      "板1 算法服务 :" + (host.port || "35003"),
      !!host.online,
      host.online ? (host.task_running ? "运行中" : "就绪") : "离线",
      host.online ? "online" : "offline"
    ));

    var chassisOnline = !!chassis.is_online;
    grid.appendChild(healthItem(
      "M20S 底盘 30003",
      chassisOnline,
      chassisOnline ? ("在线 · H " + (toNum(chassis.height) !== null ? toNum(chassis.height).toFixed(2) : "--") + "m") : "通信断开",
      chassisOnline ? "online" : "offline"
    ));

    Object.keys(ai).forEach(function (key) {
      var service = ai[key] || {};
      var label = key.replace("detector_", "AI 服务 :");
      var latency = toNum(service.latency_ms);
      grid.appendChild(healthItem(
        label,
        !!service.online,
        service.online ? ("就绪" + (latency !== null ? " · " + latency + " ms" : "")) : "离线",
        service.online ? "online" : "offline"
      ));
    });

    Object.keys(cameras).forEach(function (key) {
      var camera = cameras[key] || {};
      var stream = camera.stream || null;
      var online = !!camera.port_554_online;
      var streaming = !!(stream && stream.connected);
      grid.appendChild(healthItem(
        "海康 " + key + " · " + (camera.ip || "--"),
        online,
        online ? (streaming ? "554 正常 · 读流中" : "554 正常") : "554 不通",
        online ? "online" : "offline"
      ));
    });

    var rgbdReadyFlag = !!rgbd.is_data_ready;
    var rgbdStream = rgbd.stream || {};
    var colorAge = toNum(rgbdStream.color_age_ms);
    grid.appendChild(healthItem(
      "奥比中光 RGBD · ROS2",
      rgbdReadyFlag,
      rgbdReadyFlag ? ("有数据" + (colorAge !== null ? " · " + Math.round(colorAge) + " ms" : "")) : "等待话题",
      rgbdReadyFlag ? "online" : "unknown"
    ));

    $("overview-time").textContent = "最后检查 " + (data.timestamp || "--");
  }

  async function fetchOverview() {
    try {
      var response = await fetch("/api/debug/overview", { cache: "no-store" });
      if (!response.ok) return;
      var json = await response.json();
      if (json.code === 0) renderOverview(json.data || {});
    } catch (err) {
      // 体检失败不打断实时画面
    }
  }

  function restartStream() {
    var image = $("live-img");
    var empty = $("video-empty");
    var overlay = $("overlay-toggle").checked ? "1" : "0";
    clearTimeout(S.streamRetry);
    empty.style.display = "flex";
    empty.textContent = "正在连接 " + camLabel(S.cam) + " 实时视频流...";

    image.onload = function () {
      empty.style.display = "none";
    };
    image.onerror = function () {
      empty.style.display = "flex";
      empty.textContent = "视频流中断，2 秒后自动重连...";
      clearTimeout(S.streamRetry);
      S.streamRetry = setTimeout(restartStream, 2000);
    };

    var requestedCam = S.cam;
    setTimeout(function () {
      if (S.cam === requestedCam) empty.style.display = "none";
    }, 2000);

    image.src = "/api/debug/live.mjpg?cam=" + encodeURIComponent(S.cam) +
      "&overlay=" + overlay + "&_=" + Date.now();
  }

  function setCam(cam, button) {
    S.cam = cam;
    document.querySelectorAll(".cam-tab").forEach(function (tab) {
      tab.classList.toggle("active", tab.dataset.cam === cam);
    });
    if (button) button.blur();
    restartStream();
  }

  function switchTab(name) {
    document.querySelectorAll(".tab-btn").forEach(function (btn) {
      btn.classList.toggle("active", btn.dataset.tab === name);
    });
    document.querySelectorAll(".tab-panel").forEach(function (panel) {
      panel.classList.toggle("active", panel.id === "panel-" + name);
    });
    if (name === "charts") {
      // 隐藏时 canvas 宽度为 0，切回曲线页立即按当前宽度重绘
      drawCharts();
    } else if (name === "logs" && $("log-follow").checked) {
      var box = $("terminal");
      box.scrollTop = box.scrollHeight;
    }
  }

  function onDetectorChange(value) {
    $("custom-url-group").style.display = value === "custom" ? "block" : "none";
    if (value.indexOf("8050") >= 0) $("target-labels").value = "person";
    else if (value.indexOf("8010") >= 0) $("target-labels").value = "person,vehicle";
    else if (value.indexOf("8040") >= 0) $("target-labels").value = "helmet";
    else if (value.indexOf("8053") >= 0) $("target-labels").value = "car,plate";
  }

  function getDetectorUrl() {
    var select = $("detector-url").value;
    return select === "custom" ? $("custom-detector-url").value : select;
  }

  async function startTask() {
    if (!window.confirm("确定启动 M20S 目标逼近任务？底盘将自动站立并开始搜寻、旋转和前进。")) {
      return;
    }
    var payload = {
      task_type: Number($("task-type").value),
      detector_url: getDetectorUrl(),
      labels: $("target-labels").value.split(",").map(function (item) { return item.trim(); }).filter(Boolean),
      confidence: Number($("target-conf").value),
      expect_distance_m: Number($("expect-distance").value)
    };
    try {
      var response = await fetch("/tasks/start", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(payload)
      });
      var json = await response.json();
      toast(json.message || "启动请求已发送", json.code === 888 ? "" : "warn");
      fetchLive();
      setTimeout(fetchOverview, 600);
    } catch (err) {
      toast("启动失败：" + err.message, "error");
    }
  }

  async function stopTask() {
    try {
      var response = await fetch("/tasks/stop", { method: "POST" });
      var json = await response.json();
      toast(json.message || "中止请求已发送", json.code === 888 ? "" : "warn");
      fetchLive();
    } catch (err) {
      toast("中止失败：" + err.message, "error");
    }
  }

  async function sendJog(action, value) {
    var payload = { action: action };
    if (action === "turn") payload.angle = value;
    if (action === "move") payload.dist = value;
    try {
      var response = await fetch("/api/debug/jog", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(payload)
      });
      var json = await response.json();
      toast(json.message || "动作已下发", json.code === 0 ? "" : "warn");
      fetchLive();
    } catch (err) {
      toast("动作下发失败：" + err.message, "error");
    }
  }

  function scheduleLive() {
    clearTimeout(S.liveTimer);
    S.liveTimer = setTimeout(async function () {
      if (S.autoLive && !document.hidden) {
        await fetchLive();
      }
      scheduleLive();
    }, 1000);
  }

  function scheduleLogs() {
    clearTimeout(S.logTimer);
    S.logTimer = setTimeout(async function () {
      if (S.autoLive && !document.hidden) {
        await fetchLogs();
      }
      scheduleLogs();
    }, 2000);
  }

  function scheduleOverview() {
    clearTimeout(S.overviewTimer);
    S.overviewTimer = setTimeout(async function () {
      if (!document.hidden) {
        await fetchOverview();
      }
      scheduleOverview();
    }, 15000);
  }

  // 页面按钮使用内联 onclick/onchange，必须显式暴露到全局作用域
  window.setCam = setCam;
  window.switchTab = switchTab;
  window.clearLogs = clearLogs;
  window.clearEvents = clearEvents;
  window.startTask = startTask;
  window.stopTask = stopTask;
  window.sendJog = sendJog;
  window.onDetectorChange = onDetectorChange;

  document.addEventListener("DOMContentLoaded", function () {
    $("auto-live").addEventListener("change", function () {
      S.autoLive = this.checked;
      if (S.autoLive) {
        fetchLive();
        fetchLogs();
      }
    });

    $("overlay-toggle").addEventListener("change", function () {
      restartStream();
    });

    var resizeTimer = null;
    window.addEventListener("resize", function () {
      clearTimeout(resizeTimer);
      resizeTimer = setTimeout(drawCharts, 200);
    });

    setCam("rgbd", null);
    fetchOverview();
    fetchLive();
    fetchLogs();
    scheduleLive();
    scheduleLogs();
    scheduleOverview();
  });
})();
</script>
</body>
</html>
"""
