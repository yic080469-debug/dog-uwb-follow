"""
RGB 广角全景与单帧目标检测模块
对接自研算法检测器 (InternalDetectorClient)
"""

import json
import math
import os
import time
from typing import Any, Dict, List, Optional, Tuple, Union

import cv2
import numpy as np
import requests

from base_path import *
from camera_hub import CAMERA_HUB
from common import logging
from detector_client import InternalDetectorClient
from runtime_state import RUNTIME_STATE


def _bbox_iou(a, b) -> float:
    ax1, ay1, ax2, ay2 = a[:4]
    bx1, by1, bx2, by2 = b[:4]
    ix1, iy1 = max(ax1, bx1), max(ay1, by1)
    ix2, iy2 = min(ax2, bx2), min(ay2, by2)
    inter = max(0.0, ix2 - ix1) * max(0.0, iy2 - iy1)
    if inter <= 0.0:
        return 0.0
    area_a = max(0.0, ax2 - ax1) * max(0.0, ay2 - ay1)
    area_b = max(0.0, bx2 - bx1) * max(0.0, by2 - by1)
    union = area_a + area_b - inter
    return inter / union if union > 0.0 else 0.0


def _bbox_area(bbox) -> float:
    return max(0.0, bbox[2] - bbox[0]) * max(0.0, bbox[3] - bbox[1])


def _bbox_center(bbox) -> Tuple[float, float]:
    return ((bbox[0] + bbox[2]) / 2.0, (bbox[1] + bbox[3]) / 2.0)


def _center_distance(a, b) -> float:
    ax, ay = _bbox_center(a)
    bx, by = _bbox_center(b)
    return math.hypot(ax - bx, ay - by)


class eventDetectInRgb(object):
    """负责通过自研 AI 检测器进行 RGB 图像检测与偏航角解算"""

    def __init__(self, config: dict):
        self.config = config
        self.detector_client = InternalDetectorClient(config)
        self.cams_info = config.get("rgb_cams_info", {})
        self.cams_order = config.get("rgb_cams_order", ["front", "left", "right"])
        self._scan_count = 0
        # 按来源(rgbd / 各广角相机)分别维护目标锁，避免多目标间来回切换
        self._target_locks = {}

    def reset_target_lock(self, reason: str = "") -> None:
        if self._target_locks:
            logging.info(f"多目标锁: 重置 {list(self._target_locks)} {reason}".strip())
        self._target_locks = {}

    def _select_candidate(self, source: str, candidates: List[dict], img_sz: Tuple[int, int]):
        """多目标选择：首次居中优先，之后按与上一帧框的 IoU/中心距续跟。"""
        if not candidates:
            return None

        now = time.time()
        reacquire_sec = float(self.config.get("multi_target_reacquire_sec", 1.5))
        iou_thresh = float(self.config.get("multi_target_lock_iou", 0.15))
        lock = self._target_locks.get(source)
        if lock and (now - lock["ts"]) > reacquire_sec:
            logging.info(f"多目标锁[{source}]: 超过 {reacquire_sec:.1f}s 未续跟，重新选择目标")
            self._target_locks.pop(source, None)
            lock = None

        if lock:
            prev = lock["bbox"]
            best = max(candidates, key=lambda obj: _bbox_iou(obj["bbox"], prev))
            iou = _bbox_iou(best["bbox"], prev)
            if iou >= iou_thresh:
                selected, reason = best, f"IoU={iou:.2f} 续跟"
            else:
                # 目标快速移动时 IoU 会骤降，允许在中心距不超过 1 倍框对角线内续跟；
                # 超出范围视为原目标离开，不立即改锁到其他人
                prev_diag = math.hypot(prev[2] - prev[0], prev[3] - prev[1])
                near = [
                    obj for obj in candidates
                    if _center_distance(obj["bbox"], prev) <= prev_diag
                ]
                if near:
                    selected = min(near, key=lambda obj: _center_distance(obj["bbox"], prev))
                    reason = f"中心续跟 距离={_center_distance(selected['bbox'], prev):.0f}px"
                else:
                    selected, reason = None, "锁定目标暂未匹配"
        else:
            width = max(float(img_sz[0]), 1.0)
            offsets = [
                abs(_bbox_center(obj["bbox"])[0] - width / 2.0) / width
                for obj in candidates
            ]
            min_offset = min(offsets)
            # 中心偏移接近时优先选更大的框（距离更近）
            tied = [obj for obj, off in zip(candidates, offsets) if off <= min_offset + 0.05]
            selected = max(tied, key=lambda obj: _bbox_area(obj["bbox"]))
            reason = f"初始居中 偏移={min_offset:.2f}"

        if selected is not None:
            self._target_locks[source] = {
                "bbox": list(selected["bbox"]),
                "ts": now,
                "label": selected["label"],
                "confidence": selected["confidence"],
            }

        if len(candidates) > 1:
            if selected is not None:
                logging.info(
                    f"多目标选择[{source}]: 候选 {len(candidates)}，{reason}，"
                    f"label={selected['label']}, conf={selected['confidence']:.2f}, "
                    f"bbox={[int(round(v)) for v in selected['bbox']]}"
                )
            else:
                logging.warning(
                    f"多目标选择[{source}]: 候选 {len(candidates)}，{reason}，本帧不输出目标"
                )
        return selected

    def get_channels(self):
        """兼容原有接口：获取相机配置列表，并预热各相机的常驻读流。"""
        logging.debug(f"已配置相机列表: {self.cams_order}")
        for cam_pos in self.cams_order:
            rtsp_url = self.cams_info.get(cam_pos, {}).get("rtsp_url")
            if rtsp_url:
                CAMERA_HUB.get_worker(
                    cam_pos, rtsp_url,
                    capture_fps=float(self.config.get("rtsp_capture_fps", 8)),
                )
        return self.cams_info

    def _get_camera_frame(self, cam_pos: str, wait_sec: float = 0.0):
        rtsp_url = self.cams_info.get(cam_pos, {}).get("rtsp_url")
        if not rtsp_url:
            return None
        return CAMERA_HUB.get_frame(
            cam_pos,
            rtsp_url,
            max_age=float(self.config.get("rtsp_frame_max_age_sec", 3.0)),
            wait_sec=wait_sec,
            capture_fps=float(self.config.get("rtsp_capture_fps", 8)),
        )

    def detect_target_with_ai_img_det(
        self,
        bgr: np.ndarray,
        alg_type: Optional[str] = None,
        custom_detector_url: Optional[str] = None,
        custom_labels: Optional[List[str]] = None,
        custom_conf: Optional[float] = None,
    ) -> Optional[Tuple[List[int], List[float], Tuple[int, int]]]:
        """
        调用自研 AI 服务检测传入的单帧 BGR 图像
        :return: (rect_int, rect_float, (width, height))
        """
        if bgr is None:
            return None

        # 如果传入了特定的算法类别或标签
        labels = custom_labels
        if not labels and alg_type and alg_type not in ("local_approach", "global_search"):
            labels = [alg_type]

        inferred = self.detector_client.detect_candidates(
            bgr_img=bgr,
            service_url=custom_detector_url,
            target_labels=labels,
            confidence=custom_conf,
        )
        if not inferred:
            return None

        candidates, img_sz, cost_ms = inferred
        chosen = self._select_candidate("rgbd", candidates, img_sz)
        if chosen is None:
            return None

        x1, y1, x2, y2 = chosen["bbox"]
        rect_int = [int(round(x1)), int(round(y1)), int(round(x2)), int(round(y2))]
        rect_float = [float(x1), float(y1), float(x2), float(y2)]
        logging.info(
            f"AI检测命中目标: label={chosen['label']}, conf={chosen['confidence']:.3f}, "
            f"bbox={rect_int}, 原图={int(img_sz[0])}x{int(img_sz[1])}, 耗时={cost_ms:.1f}ms"
        )
        return (rect_int, rect_float, img_sz)

    def detect_target_with_ai_trig_det(
        self,
        alg_type: Optional[str] = None,
        custom_detector_url: Optional[str] = None,
        custom_labels: Optional[List[str]] = None,
        custom_conf: Optional[float] = None,
    ) -> Tuple[Optional[float], Optional[float], Optional[Tuple[str, List[int], Tuple[int, int]]]]:
        """
        全局搜索时逐个检查相机（前、左、右）触发目标检测
        :return: (angle_rad, angle_deg, (cam_pos, rect, (w, h)))
        """
        logging.debug("全局搜寻模式：扫描各视角相机目标...")
        total = len(self.cams_order)
        # 依次遍历配置好的相机视角，全部复用常驻读流的最新帧
        for idx, cam_pos in enumerate(self.cams_order):
            RUNTIME_STATE.update_scan(camera=cam_pos, index=idx + 1, total=total, hit=None)
            wait_sec = float(self.config.get("rtsp_first_frame_wait_sec", 1.2)) if idx == 0 and self._scan_count == 0 else 0.0
            frame = self._get_camera_frame(cam_pos, wait_sec=wait_sec)
            if frame is None:
                RUNTIME_STATE.update_scan(camera=cam_pos, index=idx + 1, total=total, hit=False)
                logging.warning(f"相机 [{cam_pos}] 暂无可用帧，跳过本次检测")
                continue

            started = time.time()
            inferred = self.detector_client.detect_candidates(
                bgr_img=frame,
                service_url=custom_detector_url,
                target_labels=custom_labels,
                confidence=custom_conf,
            )
            detect_ms = round((time.time() - started) * 1000.0, 1)
            result = None
            if inferred:
                candidates, img_sz, _ = inferred
                chosen = self._select_candidate(cam_pos, candidates, img_sz)
                if chosen is not None:
                    x1, y1, x2, y2 = chosen["bbox"]
                    rect = [int(round(x1)), int(round(y1)), int(round(x2)), int(round(y2))]
                    result = (rect, [float(x1), float(y1), float(x2), float(y2)], img_sz)
            RUNTIME_STATE.update_scan(
                camera=cam_pos, index=idx + 1, total=total,
                hit=bool(result), detect_ms=detect_ms,
            )

            if result:
                rect, rect_float, sz_wh = result
                angle_rad, angle_deg = self.calculate_raw_angle_degree_with_rgb_cam(
                    cam_pos, sz_wh, rect
                )
                RUNTIME_STATE.update_vision(
                    visible=True,
                    source=cam_pos,
                    bbox=list(rect),
                    yaw_error_deg=round(angle_deg, 2),
                    infer_ms=detect_ms,
                    distance_m=None,
                )
                RUNTIME_STATE.note_event(
                    f"相机 [{cam_pos}] 锁定目标，偏航 {angle_deg:+.1f}°", level="target"
                )
                logging.info(
                    f"在相机 [{cam_pos}] 发现目标！计算偏航角: {angle_deg:.1f}° ({angle_rad:.3f} rad)"
                )
                self._scan_count += 1
                return (angle_rad, angle_deg, (cam_pos, rect, sz_wh))

        self._scan_count += 1
        return (None, None, None)

    def calculate_raw_angle_degree_with_rgb_cam(
        self,
        cam_pos: str,
        img_sz_wh: tuple,
        object_box: Union[list, tuple, np.ndarray],
    ) -> Tuple[float, float]:
        """
        根据目标在 RGB 相机图像中的中心点位置，结合安装角与焦距计算所需偏航角
        :param cam_pos: front / left / right
        :param img_sz_wh: (width, height)
        :param object_box: [x1, y1, x2, y2]
        :return: (angle_rad, angle_deg)
        """
        cam_info = self.cams_info.get(cam_pos, {})
        setting_angle = float(cam_info.get("setting_angle_degree", 0.0))
        fx_pix = float(cam_info.get("fx_pix", 541.0))

        w, h = img_sz_wh
        x1, y1, x2, y2 = [float(v) for v in object_box[:4]]
        cx = (x1 + x2) / 2.0
        cx0 = w / 2.0

        # 云深处/M20 坐标系：右手系，逆时针转向为正
        angle_rad = -np.arctan((cx - cx0) / fx_pix)
        angle_deg = np.degrees(angle_rad)
        angle_deg += setting_angle
        angle_rad = np.radians(angle_deg)

        return (angle_rad, angle_deg)
