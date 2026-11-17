import copy
import os
import threading
import time
from typing import Optional, Tuple, Union

import cv2
import numpy as np
import requests

from base_path import *
from camera_hub import CAMERA_HUB
from common import init_logging, logging
from detector_client import InternalDetectorClient
from runtime_state import RUNTIME_STATE

# 检查 ROS 2 依赖是否存在
try:
    import rclpy
    from cv_bridge import CvBridge
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import (
        QoSDurabilityPolicy,
        QoSHistoryPolicy,
        QoSProfile,
        QoSReliabilityPolicy,
    )
    from sensor_msgs.msg import CameraInfo, Image

    HAS_ROS2 = True
except ImportError:
    HAS_ROS2 = False
    logging.warning("当前环境未检测到 ROS 2 (rclpy/cv_bridge)，将启用模拟/备用视觉输入模式")


class eventMeasureInRgbd(object):
    """
    RGB-D 深度空间测量与目标 3D 坐标解算器
    相机坐标系定义：X向右，Y向下，Z向前（光轴）
    机器人本体坐标系定义：右手系，X向前，Y向左，Z向上

    RGB-D 话题采用常驻订阅 + 最新帧缓存，避免每轮闭环重新创建订阅与执行器。
    """

    def __init__(self, config: dict):
        self.config = config
        self.detector_client = InternalDetectorClient(config)
        self.bridge = CvBridge() if HAS_ROS2 else None
        self.rclpy_context = None
        self.ros2_node = None
        self.caminfo_msg = None
        self.color_caminfo_msg = None
        self._caminfo_is_default = False

        self._frame_lock = threading.RLock()
        self._latest_color_msg = None
        self._latest_color_ts = 0.0
        self._color_seq = 0
        self._color_cache_seq = -1
        self._color_cache = None
        self._latest_depth_msg = None
        self._latest_depth_ts = 0.0
        self._depth_seq = 0
        self._depth_cache_seq = -1
        self._depth_cache = None
        self._ros_stream_started = False
        self._color_sub = None
        self._depth_sub = None
        self._executor = None
        self._spin_thread = None
        self._warn_ts = {}
        self._http_frame = None
        self._http_frame_ts = 0.0
        self._http_fail_ts = 0.0

        self.cam_mode = str(self.config.get("rgbd_cam_mode", "http")).lower()
        if self.cam_mode == "ros2" and HAS_ROS2:
            self._init_ros()
            if self.ros2_node is not None:
                self._get_camera_intrinsic_safe()
                self._start_ros_stream()
            else:
                self._setup_default_caminfo()
                self.cam_mode = "http"
        else:
            if self.cam_mode == "ros2" and not HAS_ROS2:
                logging.warning("配置为 ROS2 模式但环境缺少 rclpy，自动降级为 HTTP 快照模式")
            self.cam_mode = "http" if self.cam_mode == "ros2" else self.cam_mode
            self._setup_default_caminfo(
                width=int(self.config.get("rgbd_cam_width", 640)),
                height=int(self.config.get("rgbd_cam_height", 360)),
            )

    # ==================== ROS 2 初始化 ====================

    def _init_ros(self):
        """初始化 ROS 2 节点信息"""
        try:
            logging.info("*" * 80)
            logging.info("初始化 ROS 2 节点与 DDS 域...")
            domain_id = str(self.config.get("ros_domain_id", 0))
            os.environ["ROS_DOMAIN_ID"] = domain_id
            os.environ["ROS_LOCALHOST_ONLY"] = "0"

            self.rclpy_context = rclpy.Context()
            if not self.rclpy_context.ok():
                rclpy.init(context=self.rclpy_context)

            node_name = self.config.get(
                "local_ros_node_name", "m20s_search_and_approach"
            )
            self.ros2_node = Node(node_name, context=self.rclpy_context)
            logging.info(f"ROS 2 节点创建成功: {node_name}")
            init_logging(level=self.config.get("log_level", 20))
            logging.info("*" * 80)
        except Exception as err:
            logging.error(f"ROS 2 初始化异常: {err}")
            self.ros2_node = None

    def _setup_default_caminfo(self, width: int = 640, height: int = 360):
        """设置当前实际深度相机 (奥比中光 Gemini 335L) 标定内参"""
        fx = float(self.config.get("rgbd_cam_fx", 320.0))
        fy = float(self.config.get("rgbd_cam_fy", 320.0))
        cx = width / 2.0
        cy = height / 2.0
        k_matrix = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]

        logging.info(f"配置深度相机 (Gemini 335L) 内参: {width}x{height}, fx={fx:.1f}, fy={fy:.1f}, cx={cx:.1f}, cy={cy:.1f}")
        if HAS_ROS2:
            self.caminfo_msg = CameraInfo()
            self.caminfo_msg.width = width
            self.caminfo_msg.height = height
            self.caminfo_msg.k = k_matrix
        else:
            class MockCamInfo:
                pass
            self.caminfo_msg = MockCamInfo()
            self.caminfo_msg.width = width
            self.caminfo_msg.height = height
            self.caminfo_msg.k = k_matrix
        self._caminfo_is_default = True

    def _get_camera_intrinsic_safe(self):
        """安全尝试获取彩色/深度相机内参，若未能及时收到则使用默认内参，避免服务启动崩溃"""
        logging.info("尝试订阅彩色/深度相机内参话题...")
        caminfo_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
            depth=1,
        )

        temp_infos = {"depth": None, "color": None}
        lock = threading.Lock()

        def _make_caminfo_cb(kind):
            def _caminfo_cb(msg):
                with lock:
                    temp_infos[kind] = msg

            return _caminfo_cb

        depth_topic = self.config.get(
            "rgbd_cam_depth_intrinsic_topic", "/camera/depth/camera_info"
        )
        color_topic = self.config.get(
            "rgbd_cam_rgb_intrinsic_topic", "/camera/color/camera_info"
        )
        caminfo_subs = [
            self.ros2_node.create_subscription(
                CameraInfo, depth_topic, _make_caminfo_cb("depth"), caminfo_qos
            ),
            self.ros2_node.create_subscription(
                CameraInfo, color_topic, _make_caminfo_cb("color"), caminfo_qos
            ),
        ]

        executor = SingleThreadedExecutor(context=self.rclpy_context)
        executor.add_node(self.ros2_node)
        spin_thread = threading.Thread(target=executor.spin, daemon=True)
        spin_thread.start()

        max_attempts = min(5, int(self.config.get("rgbd_caminfo_max_attempts", 5)))
        poll_interval = float(self.config.get("rgbd_caminfo_poll_interval", 0.5))

        for _ in range(max_attempts):
            with lock:
                if temp_infos["depth"] and temp_infos["color"]:
                    break
            time.sleep(poll_interval)

        with lock:
            depth_info = copy.deepcopy(temp_infos["depth"]) if temp_infos["depth"] else None
            color_info = copy.deepcopy(temp_infos["color"]) if temp_infos["color"] else None

        executor.shutdown(timeout_sec=0.5)
        for sub in caminfo_subs:
            try:
                self.ros2_node.destroy_subscription(sub)
            except Exception:
                pass

        if depth_info is not None:
            self.caminfo_msg = depth_info
            self._caminfo_is_default = False
            logging.info(
                "成功从 ROS 话题获取深度相机内参: %sx%s, fx=%.1f",
                depth_info.width,
                depth_info.height,
                float(depth_info.k[0]),
            )
        else:
            logging.warning(
                f"未在 {max_attempts * poll_interval}s 内收到内参话题 {depth_topic}，采用奥比中光默认内参"
            )
            self._setup_default_caminfo()

        if color_info is not None:
            self.color_caminfo_msg = color_info
            logging.info(
                "成功从 ROS 话题获取彩色相机内参: %sx%s, fx=%.1f",
                color_info.width,
                color_info.height,
                float(color_info.k[0]),
            )
        else:
            logging.warning(
                f"未在 {max_attempts * poll_interval}s 内收到彩色内参话题 {color_topic}，"
                "将按深度内参等比例推导彩色内参"
            )

    @staticmethod
    def _intrinsics_from_caminfo(info, frame_w=None, frame_h=None):
        """提取内参；若实际图像尺寸与标定尺寸不同，按比例缩放。"""
        if info is None:
            return None
        try:
            width = float(getattr(info, "width", 0) or 0)
            height = float(getattr(info, "height", 0) or 0)
            raw_k = getattr(info, "k", None)
            if raw_k is None:
                return None
            # rclpy 的 CameraInfo.k 是 numpy.ndarray，不能直接做真值判断
            k = [float(v) for v in raw_k]
        except Exception:
            return None
        if width <= 0 or height <= 0 or len(k) < 6:
            return None

        fx, fy = float(k[0]), float(k[4])
        cx, cy = float(k[2]), float(k[5])
        if frame_w and frame_h and frame_w > 0 and frame_h > 0:
            sx, sy = float(frame_w) / width, float(frame_h) / height
            fx *= sx
            cx *= sx
            fy *= sy
            cy *= sy
            width, height = float(frame_w), float(frame_h)
        return {
            "width": width,
            "height": height,
            "fx": fx,
            "fy": fy,
            "cx": cx,
            "cy": cy,
        }

    def _get_color_intrinsics(self, frame_w=None, frame_h=None):
        intr = self._intrinsics_from_caminfo(self.color_caminfo_msg, frame_w, frame_h)
        if intr is not None:
            return intr
        # 彩色内参缺失时，按深度内参和分辨率比例推导（Gemini 335L 彩色/深度 FOV 接近）
        intr = self._intrinsics_from_caminfo(self.caminfo_msg, frame_w, frame_h)
        if intr is not None:
            return intr

        width = float(frame_w or self.config.get("rgbd_cam_width", 1280))
        height = float(frame_h or self.config.get("rgbd_cam_height", 720))
        return {
            "width": width,
            "height": height,
            "fx": float(self.config.get("rgbd_cam_fx", 541.0)),
            "fy": float(self.config.get("rgbd_cam_fy", 541.0)),
            "cx": width / 2.0,
            "cy": height / 2.0,
        }

    def _start_ros_stream(self):
        """常驻订阅彩色/深度话题，回调仅保存最新消息，按需解码。"""
        if not HAS_ROS2 or self.ros2_node is None or self._ros_stream_started:
            return False
        try:
            rel = str(self.config.get("rgbd_qos_reliability", "reliable")).lower()
            reliability = (
                QoSReliabilityPolicy.BEST_EFFORT
                if rel == "best_effort"
                else QoSReliabilityPolicy.RELIABLE
            )
            stream_qos = QoSProfile(
                history=QoSHistoryPolicy.KEEP_LAST,
                depth=int(self.config.get("rgbd_qos_stream_depth", 10)),
                reliability=reliability,
                durability=QoSDurabilityPolicy.VOLATILE,
            )
            rgb_topic = self.config.get("rgbd_cam_rgb_topic", "/camera/color/image_raw")
            depth_topic = self.config.get("rgbd_cam_depth_topic", "/camera/depth/image_raw")

            self._color_sub = self.ros2_node.create_subscription(
                Image, rgb_topic, self._on_color_msg, stream_qos
            )
            self._depth_sub = self.ros2_node.create_subscription(
                Image, depth_topic, self._on_depth_msg, stream_qos
            )
            self._executor = SingleThreadedExecutor(context=self.rclpy_context)
            self._executor.add_node(self.ros2_node)
            self._spin_thread = threading.Thread(
                target=self._spin_executor, name="M20S_RGBD_Spin", daemon=True
            )
            self._spin_thread.start()
            self._ros_stream_started = True
            logging.info(
                "RGB-D 常驻订阅已启动: color=%s, depth=%s (qos=%s)",
                rgb_topic, depth_topic, rel,
            )
            return True
        except Exception as err:
            logging.error(f"RGB-D 常驻订阅启动失败，将使用 HTTP 快照降级: {err}")
            self._ros_stream_started = False
            return False

    def _spin_executor(self):
        try:
            self._executor.spin()
        except Exception as err:
            logging.error(f"RGB-D 常驻订阅 spin 线程异常退出: {err}")

    def _on_color_msg(self, msg):
        with self._frame_lock:
            self._latest_color_msg = msg
            self._latest_color_ts = time.time()
            self._color_seq += 1

    def _on_depth_msg(self, msg):
        with self._frame_lock:
            self._latest_depth_msg = msg
            self._latest_depth_ts = time.time()
            self._depth_seq += 1

    def _warn_throttled(self, key: str, message: str, interval: float = 10.0):
        now = time.time()
        if now - self._warn_ts.get(key, 0.0) >= interval:
            self._warn_ts[key] = now
            logging.warning(message)

    def _decode_color(self, msg, seq: int):
        with self._frame_lock:
            if self._color_cache_seq == seq and self._color_cache is not None:
                return self._color_cache
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as err:
            self._warn_throttled("color_decode", f"彩色图解码失败: {err}")
            return None
        with self._frame_lock:
            self._color_cache = bgr
            self._color_cache_seq = seq
        return bgr

    def _decode_depth(self, msg, seq: int):
        with self._frame_lock:
            if self._depth_cache_seq == seq and self._depth_cache is not None:
                return self._depth_cache
        try:
            if msg.encoding == "16UC1":
                depth = self.bridge.imgmsg_to_cv2(msg, "16UC1")
                depth = depth.astype(np.float32) * float(
                    self.config.get("rgbd_cam_depth_scale_to_m", 0.001)
                )
            else:
                depth = self.bridge.imgmsg_to_cv2(msg, "32FC1")
        except Exception as err:
            self._warn_throttled("depth_decode", f"深度图解码失败: {err}")
            return None
        with self._frame_lock:
            self._depth_cache = depth
            self._depth_cache_seq = seq
        return depth

    def _ros_latest(self, max_age: float):
        now = time.time()
        with self._frame_lock:
            color_msg = self._latest_color_msg
            color_ts = self._latest_color_ts
            color_seq = self._color_seq
            depth_msg = self._latest_depth_msg
            depth_ts = self._latest_depth_ts
            depth_seq = self._depth_seq
        if color_msg is None or now - color_ts > max_age:
            return None, None
        if depth_msg is None or now - depth_ts > max_age:
            return None, None
        return (color_msg, color_seq), (depth_msg, depth_seq)

    # ==================== 帧获取接口 ====================

    def _get_actual_rgb_frame(self) -> Optional[np.ndarray]:
        """获取深度相机的实时 RGB 帧（HTTP 快照带短缓存，避免刷屏请求）。"""
        cache_sec = float(self.config.get("rgbd_http_snapshot_cache_sec", 0.25))
        now = time.time()
        with self._frame_lock:
            if self._http_frame is not None and now - self._http_frame_ts < cache_sec:
                return self._http_frame
            if now - self._http_fail_ts < 1.0:
                return None

        http_urls = [
            self.config.get("rgbd_cam_http_url", "http://10.21.33.206:18095/snapshot"),
            "http://127.0.0.1:18095/snapshot",
            "http://localhost:18095/snapshot",
        ]
        for url in http_urls:
            try:
                resp = requests.get(url, timeout=0.8)
                if resp.status_code == 200 and len(resp.content) > 1000:
                    arr = np.frombuffer(resp.content, dtype=np.uint8)
                    frame = cv2.imdecode(arr, cv2.IMREAD_COLOR)
                    if frame is not None and frame.size > 0:
                        h, w = frame.shape[:2]
                        if self.caminfo_msg is not None and (
                            self.caminfo_msg.width != w or self.caminfo_msg.height != h
                        ):
                            if self._caminfo_is_default:
                                self._setup_default_caminfo(width=w, height=h)
                        with self._frame_lock:
                            self._http_frame = frame
                            self._http_frame_ts = time.time()
                        return frame
            except Exception:
                pass

        front_cam = self.config.get("rgb_cams_info", {}).get("front", {})
        rtsp_url = front_cam.get("rtsp_url")
        if rtsp_url:
            frame = CAMERA_HUB.get_frame(
                "front",
                rtsp_url,
                max_age=float(self.config.get("rtsp_frame_max_age_sec", 3.0)),
                wait_sec=0.8,
                capture_fps=float(self.config.get("rtsp_capture_fps", 8)),
            )
            if frame is not None:
                with self._frame_lock:
                    self._http_frame = frame
                    self._http_frame_ts = time.time()
                return frame

        with self._frame_lock:
            self._http_fail_ts = time.time()
        return None

    def _get_camera_rgbd_once(self):
        """HTTP 降级路径：仅返回 RGB 帧（深度置零），保持旧接口兼容。"""
        rgb_frame = self._get_actual_rgb_frame()
        if rgb_frame is not None:
            h, w = rgb_frame.shape[:2]
            depth = np.zeros((h, w), dtype=np.float32)
            return (rgb_frame, depth)
        self._warn_throttled(
            "http_rgbd", "未能从深度相机 HTTP/RTSP 接口获取到实时 RGB 帧", interval=10.0
        )
        return None

    def get_rgbd_and_caminfo(self, max_age: Optional[float] = None):
        """获取最新 RGBD 帧与内参（ROS2 常驻缓存优先，HTTP 快照兜底）。"""
        max_age = (
            float(self.config.get("rgbd_frame_max_age_sec", 2.0))
            if max_age is None
            else float(max_age)
        )

        if self.cam_mode == "ros2" and self._ros_stream_started:
            color_ref, depth_ref = self._ros_latest(max_age)
            if color_ref is not None and depth_ref is not None:
                color_msg, color_seq = color_ref
                depth_msg, depth_seq = depth_ref
                bgr = self._decode_color(color_msg, color_seq)
                depth = self._decode_depth(depth_msg, depth_seq)
                if bgr is not None and depth is not None:
                    return (bgr, depth, self.caminfo_msg)
            else:
                self._warn_throttled(
                    "ros_stale",
                    f"RGB-D 话题超过 {max_age:.1f}s 未更新，尝试 HTTP 快照兜底",
                )

        data = self._get_camera_rgbd_once()
        if data:
            return (*data, self.caminfo_msg)
        return None

    def get_rgbd_and_intrinsics(self):
        """兼容旧调用：返回 (ok, (rgb, depth, caminfo))"""
        data = self.get_rgbd_and_caminfo()
        if data:
            return True, data
        return False, None

    def get_latest_color_frame(self, max_age: float = 5.0) -> Optional[np.ndarray]:
        """供调试台预览的非阻塞取帧接口。"""
        if self.cam_mode == "ros2" and self._ros_stream_started:
            now = time.time()
            with self._frame_lock:
                msg = self._latest_color_msg
                ts = self._latest_color_ts
                seq = self._color_seq
            if msg is not None and now - ts <= max_age:
                frame = self._decode_color(msg, seq)
                if frame is not None:
                    return frame
        return self._get_actual_rgb_frame()

    def get_frame_age_ms(self) -> Optional[float]:
        if self.cam_mode == "ros2" and self._ros_stream_started:
            with self._frame_lock:
                ts = self._latest_color_ts
            if ts > 0:
                return round((time.time() - ts) * 1000.0, 1)
        with self._frame_lock:
            ts = self._http_frame_ts
        if ts > 0:
            return round((time.time() - ts) * 1000.0, 1)
        return None

    @staticmethod
    def _msg_stamp_sec(msg):
        try:
            stamp = msg.header.stamp
            return float(stamp.sec) + float(stamp.nanosec) * 1e-9
        except Exception:
            return None

    def get_stream_status(self) -> dict:
        now = time.time()
        with self._frame_lock:
            color_age = (now - self._latest_color_ts) * 1000.0 if self._latest_color_ts else None
            depth_age = (now - self._latest_depth_ts) * 1000.0 if self._latest_depth_ts else None
            color_seq = self._color_seq
            depth_seq = self._depth_seq
            http_ts = self._http_frame_ts
            shape = list(self._http_frame.shape[:2]) if self._http_frame is not None else None
            color_msg = self._latest_color_msg
            depth_msg = self._latest_depth_msg

        color_size = None
        depth_size = None
        if color_msg is not None:
            color_size = [int(color_msg.width), int(color_msg.height)]
        if depth_msg is not None:
            depth_size = [int(depth_msg.width), int(depth_msg.height)]

        color_stamp = self._msg_stamp_sec(color_msg) if color_msg is not None else None
        depth_stamp = self._msg_stamp_sec(depth_msg) if depth_msg is not None else None
        stamp_skew_ms = None
        if color_stamp is not None and depth_stamp is not None:
            stamp_skew_ms = round(abs(color_stamp - depth_stamp) * 1000.0, 1)

        depth_intr = self._intrinsics_from_caminfo(self.caminfo_msg)
        color_intr = self._get_color_intrinsics(
            color_size[0] if color_size else None,
            color_size[1] if color_size else None,
        )
        return {
            "mode": self.cam_mode,
            "ros_stream_started": self._ros_stream_started,
            "color_age_ms": round(color_age, 1) if color_age is not None else None,
            "depth_age_ms": round(depth_age, 1) if depth_age is not None else None,
            "color_seq": color_seq,
            "depth_seq": depth_seq,
            "http_frame_age_ms": round((now - http_ts) * 1000.0, 1) if http_ts else None,
            "frame_size": shape,
            "color_size": color_size,
            "depth_size": depth_size,
            "stamp_skew_ms": stamp_skew_ms,
            "color_intrinsic": {
                "size": [int(color_intr["width"]), int(color_intr["height"])],
                "fx": round(color_intr["fx"], 2),
                "fy": round(color_intr["fy"], 2),
                "cx": round(color_intr["cx"], 2),
                "cy": round(color_intr["cy"], 2),
            },
            "depth_intrinsic": (
                {
                    "size": [int(depth_intr["width"]), int(depth_intr["height"])],
                    "fx": round(depth_intr["fx"], 2),
                    "fy": round(depth_intr["fy"], 2),
                    "cx": round(depth_intr["cx"], 2),
                    "cy": round(depth_intr["cy"], 2),
                }
                if depth_intr is not None
                else None
            ),
        }

    # ==================== 目标位姿解算 ====================

    @staticmethod
    def _map_color_bbox_to_depth(color_bbox, color_intr, depth_intr, depth_shape):
        """把彩色像素框映射到深度像素坐标（旋转近似，Gemini 335L 基线仅 24mm）。"""
        x1, y1, x2, y2 = [float(v) for v in color_bbox]
        sx = depth_intr["fx"] / max(color_intr["fx"], 1e-6)
        sy = depth_intr["fy"] / max(color_intr["fy"], 1e-6)

        mapped = (
            (x1 - color_intr["cx"]) * sx + depth_intr["cx"],
            (y1 - color_intr["cy"]) * sy + depth_intr["cy"],
            (x2 - color_intr["cx"]) * sx + depth_intr["cx"],
            (y2 - color_intr["cy"]) * sy + depth_intr["cy"],
        )

        depth_h, depth_w = depth_shape[:2]
        center_x = (mapped[0] + mapped[2]) / 2.0
        center_y = (mapped[1] + mapped[3]) / 2.0
        inside = 0 <= center_x < depth_w and 0 <= center_y < depth_h

        roi = [
            int(np.floor(np.clip(mapped[0], 0, depth_w - 1))),
            int(np.floor(np.clip(mapped[1], 0, depth_h - 1))),
            int(np.ceil(np.clip(mapped[2], 0, depth_w - 1))),
            int(np.ceil(np.clip(mapped[3], 0, depth_h - 1))),
        ]
        return roi, bool(inside), (mapped[0], mapped[1], mapped[2], mapped[3])

    def _sample_depth_roi(self, depth: np.ndarray, roi):
        """在映射后的深度 ROI 中心区域采样，降低背景/地面混入概率。"""
        depth_h, depth_w = depth.shape[:2]
        x1, y1, x2, y2 = [int(v) for v in roi]
        x1 = max(0, min(depth_w - 1, x1))
        y1 = max(0, min(depth_h - 1, y1))
        x2 = max(0, min(depth_w - 1, x2))
        y2 = max(0, min(depth_h - 1, y2))
        if x2 <= x1 or y2 <= y1:
            return None

        roi_w, roi_h = x2 - x1, y2 - y1
        if roi_w >= 12 and roi_h >= 12:
            inset_x = max(1, int(round(roi_w * 0.2)))
            inset_y = max(1, int(round(roi_h * 0.15)))
        else:
            inset_x = inset_y = 0

        px1, px2 = x1 + inset_x, x2 - inset_x
        py1, py2 = y1 + inset_y, y2 - inset_y
        if px2 <= px1 or py2 <= py1:
            px1, px2, py1, py2 = x1, x2, y1, y2

        patch = depth[py1:py2, px1:px2]
        if patch.size == 0:
            return None

        min_m = float(self.config.get("rgbd_depth_min_m", 0.3))
        max_m = float(self.config.get("rgbd_depth_max_m", 8.0))
        valid = patch[np.isfinite(patch) & (patch > min_m) & (patch < max_m)]
        valid_ratio = float(valid.size) / float(patch.size)
        if valid.size == 0:
            return {
                "dist": None,
                "valid_ratio": 0.0,
                "spread": None,
                "patch": [px1, py1, px2, py2],
                "valid_count": 0,
            }

        percentile = float(self.config.get("rgbd_depth_percentile", 35))
        p25, p_main, p50, p75 = np.percentile(valid, [25, percentile, 50, 75])
        return {
            "dist": float(p_main),
            "valid_ratio": valid_ratio,
            "spread": float(p75 - p25),
            "p25": float(p25),
            "median": float(p50),
            "p75": float(p75),
            "patch": [px1, py1, px2, py2],
            "valid_count": int(valid.size),
        }

    def calculate_target_positon_with_rgbd_cam(
        self,
        object_box: Union[tuple, list, np.ndarray],
        depth_cam_params,
        depth: np.ndarray,
        color_size: Optional[Tuple[int, int]] = None,
        target_label: Optional[str] = None,
    ):
        """
        基于彩色 BBOX 与深度图解算目标位姿。
        彩色与深度分辨率/FOV 不同，必须先把彩色框映射到深度像素坐标再采样。
        :return: (angles, trg_xyz_or_none, meta)
        """
        if object_box is None or len(object_box) < 4 or depth is None or depth.ndim < 2:
            return None

        depth_h, depth_w = depth.shape[:2]
        if color_size and len(color_size) >= 2 and color_size[0] and color_size[1]:
            frame_w, frame_h = float(color_size[0]), float(color_size[1])
        else:
            frame_w = float(getattr(self.color_caminfo_msg, "width", 0) or depth_w)
            frame_h = float(getattr(self.color_caminfo_msg, "height", 0) or depth_h)

        color_intr = self._get_color_intrinsics(frame_w, frame_h)
        color_w, color_h = color_intr["width"], color_intr["height"]

        x1, y1, x2, y2 = [float(v) for v in object_box[:4]]
        x1 = max(0.0, min(color_w - 1.0, x1))
        y1 = max(0.0, min(color_h - 1.0, y1))
        x2 = max(0.0, min(color_w - 1.0, x2))
        y2 = max(0.0, min(color_h - 1.0, y2))
        if x2 <= x1 or y2 <= y1:
            logging.warning(f"彩色目标框无效: [{x1:.0f}, {y1:.0f}, {x2:.0f}, {y2:.0f}]")
            return None

        color_bbox = [int(round(x1)), int(round(y1)), int(round(x2)), int(round(y2))]
        cx, cy = (x1 + x2) / 2.0, (y1 + y2) / 2.0

        depth_intr = self._intrinsics_from_caminfo(depth_cam_params, depth_w, depth_h)
        if depth_intr is None:
            depth_intr = self._intrinsics_from_caminfo(self.caminfo_msg, depth_w, depth_h)
        if depth_intr is None:
            depth_intr = {
                "width": float(depth_w),
                "height": float(depth_h),
                "fx": float(self.config.get("rgbd_cam_fx", 541.0)),
                "fy": float(self.config.get("rgbd_cam_fy", 541.0)),
                "cx": depth_w / 2.0,
                "cy": depth_h / 2.0,
            }
            self._warn_throttled("depth_intr_missing", "深度内参缺失，使用配置默认值", interval=30.0)

        depth_roi, roi_inside, mapped_bbox = self._map_color_bbox_to_depth(
            color_bbox, color_intr, depth_intr, depth.shape
        )
        sample = self._sample_depth_roi(depth, depth_roi) if roi_inside else None
        if not roi_inside:
            self._warn_throttled(
                "depth_roi_outside",
                f"彩色目标框映射到深度图外: {mapped_bbox}",
                interval=10.0,
            )

        depth_measured = sample.get("dist") if sample else None
        valid_ratio = float(sample.get("valid_ratio", 0.0)) if sample else 0.0
        spread = sample.get("spread") if sample else None

        bbox_h_color = y2 - y1
        target_height = float(self.config.get("rgbd_target_height_m", 1.7))
        prior_labels = [
            str(item).strip().lower()
            for item in self.config.get("rgbd_height_prior_labels", ["person", "people", "行人"])
            if str(item).strip()
        ]
        label_key = str(target_label or "").strip().lower()
        # 身高先验只对人体类别成立，其他目标跳过框高交叉校验
        use_height_prior = bool(label_key) and any(item in label_key for item in prior_labels)
        bbox_est = None
        bbox_clipped = y1 <= 0.0 or y2 >= color_h - 1.0
        if (
            use_height_prior
            and bbox_h_color >= float(self.config.get("rgbd_bbox_min_height_px", 24))
            and not bbox_clipped
        ):
            bbox_est = float(
                np.clip(color_intr["fy"] * target_height / bbox_h_color, 0.5, 30.0)
            )

        quality_reasons = []
        quality_ok = True
        control_dist = depth_measured
        distance_source = "depth"

        if depth_measured is None:
            quality_ok = False
            quality_reasons.append("深度 ROI 无有效像素")
            if bbox_est is not None:
                control_dist = bbox_est
                distance_source = "bbox_estimate"
            else:
                distance_source = "unavailable"
        else:
            min_ratio = float(self.config.get("rgbd_depth_min_valid_ratio", 0.15))
            if valid_ratio < min_ratio:
                quality_ok = False
                quality_reasons.append(
                    f"有效深度像素 {valid_ratio:.0%} < {min_ratio:.0%}"
                )

            max_spread = float(self.config.get("rgbd_depth_max_spread_m", 2.0))
            if spread is not None and spread > max_spread:
                quality_ok = False
                quality_reasons.append(
                    f"深度离散度 {spread:.2f}m > {max_spread:.2f}m"
                )

            if bbox_est is not None:
                max_ratio = float(self.config.get("rgbd_depth_bbox_max_ratio", 2.2))
                ratio = depth_measured / bbox_est
                if ratio > max_ratio or ratio < 1.0 / max_ratio:
                    quality_ok = False
                    quality_reasons.append(
                        f"深度 {depth_measured:.2f}m 与框高估算 {bbox_est:.2f}m 不一致"
                    )
                    # 深度与目标外观尺寸冲突时，改用更保守的框高估算控制推进
                    control_dist = bbox_est
                    distance_source = "bbox_estimate"

        expect_dist = float(self.config.get("expect_distance_m", 2.0))
        raw_angle_rad = -np.arctan((cx - color_intr["cx"]) / max(color_intr["fx"], 1e-6))
        raw_angle_deg = np.degrees(raw_angle_rad)
        raw_angle_deg += float(self.config.get("rgbd_cam_setting_angle_degree", 0.0))
        raw_angle_rad = np.radians(raw_angle_deg)

        trg = None
        if control_dist is not None:
            x_cam = (cx - color_intr["cx"]) * control_dist / max(color_intr["fx"], 1e-6)
            y_cam = (cy - color_intr["cy"]) * control_dist / max(color_intr["fy"], 1e-6)
            trg = (control_dist - expect_dist, -x_cam, -y_cam)

        meta = {
            "label": target_label,
            "height_prior_used": bool(use_height_prior),
            "distance_m": round(control_dist, 3) if control_dist is not None else None,
            "distance_source": distance_source,
            "quality_ok": bool(quality_ok),
            "quality_reason": "; ".join(quality_reasons) if quality_reasons else None,
            "depth_distance_m": round(depth_measured, 3) if depth_measured is not None else None,
            "bbox_estimate_m": round(bbox_est, 3) if bbox_est is not None else None,
            "color_bbox": color_bbox,
            "depth_roi": depth_roi,
            "depth_roi_inside": roi_inside,
            "valid_ratio": round(valid_ratio, 3),
            "spread_m": round(spread, 3) if spread is not None else None,
            "color_size": [int(color_w), int(color_h)],
            "depth_size": [int(depth_w), int(depth_h)],
            "yaw_error_deg": float(round(raw_angle_deg, 2)),
        }

        RUNTIME_STATE.update_vision(
            visible=True,
            source="rgbd",
            bbox=color_bbox,
            distance_m=meta["distance_m"],
            distance_target_m=round(expect_dist, 3),
            distance_source=distance_source,
            yaw_error_deg=round(raw_angle_deg, 2),
            pixel_dx=round(cx - color_intr["cx"], 1),
            frame_age_ms=self.get_frame_age_ms(),
            color_size=meta["color_size"],
            depth_size=meta["depth_size"],
            color_bbox=color_bbox,
            depth_roi=depth_roi,
            depth_roi_inside=roi_inside,
            depth_valid_ratio=meta["valid_ratio"],
            depth_spread_m=meta["spread_m"],
            depth_distance_m=meta["depth_distance_m"],
            distance_bbox_estimate_m=meta["bbox_estimate_m"],
            quality_ok=meta["quality_ok"],
            quality_reason=meta["quality_reason"],
        )

        logging.info(
            "目标距离 %s (%s) | 深度=%s 框高估算=%s | 彩色框=%s@%s 深度ROI=%s@%s | "
            "有效=%.0f%% 离散=%s | 质量=%s%s | 偏航=%.1f°",
            f"{control_dist:.2f}m" if control_dist is not None else "--",
            distance_source,
            f"{depth_measured:.2f}m" if depth_measured is not None else "--",
            f"{bbox_est:.2f}m" if bbox_est is not None else "--",
            color_bbox,
            f"{int(color_w)}x{int(color_h)}",
            depth_roi,
            f"{int(depth_w)}x{int(depth_h)}",
            valid_ratio * 100.0,
            f"{spread:.2f}m" if spread is not None else "--",
            "OK" if quality_ok else "REJECT",
            f" ({meta['quality_reason']})" if meta["quality_reason"] else "",
            raw_angle_deg,
        )
        return (raw_angle_rad, raw_angle_deg), trg, meta
