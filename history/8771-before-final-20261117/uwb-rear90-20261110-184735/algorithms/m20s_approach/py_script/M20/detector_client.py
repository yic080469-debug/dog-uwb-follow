"""
自研 AI 目标检测客户端 (支持任意板载视觉算法模型切换)
适配板2部署的 YOLOv11(8010)、YOLOv8/行人(8050)、安全帽(8040)、车辆(8053) 等服务
"""

import base64
import time
from typing import List, Optional, Tuple

import cv2
import numpy as np
import requests

from camera_hub import CAMERA_HUB
from common import logging


class InternalDetectorClient:
    """自研算法检测客户端，对接统一的 /v1/infer 接口"""

    def __init__(self, config: dict):
        self.config = config
        self.session = requests.Session()
        self.default_service_url = config.get(
            "target_detector_base_url", "http://10.21.33.205:8050/v1/infer"
        )
        self.default_confidence = float(config.get("target_detector_confidence", 0.35))
        self.default_labels = config.get("target_detector_labels", ["person"])
        self.timeout = float(config.get("target_detector_timeout_sec", 5.0))
        self.jpeg_quality = int(config.get("target_detector_jpeg_quality", 82))
        self.max_width = int(config.get("target_detector_max_width", 0))
        # 连续服务级失败计数：图像为空/编码失败属于相机或输入问题，不计入
        self._consecutive_failures = 0
        self._last_failure_reason = ""

    @property
    def consecutive_failures(self) -> int:
        return self._consecutive_failures

    @property
    def last_failure_reason(self) -> str:
        return self._last_failure_reason

    def reset_failure_state(self):
        self._consecutive_failures = 0
        self._last_failure_reason = ""

    def _note_failure(self, reason: str):
        self._consecutive_failures += 1
        self._last_failure_reason = reason

    def _encode_payload_image(self, bgr_img: np.ndarray):
        """按配置缩放并压缩传输图，返回 (base64, scale, (orig_w, orig_h))"""
        orig_h, orig_w = bgr_img.shape[:2]
        scale = 1.0
        image = bgr_img
        if self.max_width > 0 and orig_w > self.max_width:
            scale = self.max_width / float(orig_w)
            target_h = max(1, int(round(orig_h * scale)))
            image = cv2.resize(bgr_img, (self.max_width, target_h), interpolation=cv2.INTER_AREA)

        quality = max(40, min(self.jpeg_quality, 95))
        ok, buffer = cv2.imencode(".jpg", image, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
        if not ok:
            raise RuntimeError("OpenCV 图像编码失败")
        return base64.b64encode(buffer.tobytes()).decode("utf-8"), scale, (orig_w, orig_h)

    def _infer(
        self,
        bgr_img: np.ndarray,
        service_url: Optional[str] = None,
        target_labels: Optional[List[str]] = None,
        confidence: Optional[float] = None,
    ):
        """执行一次推理，返回 (候选目标列表, 原图尺寸, 耗时ms)，失败时返回 None。"""
        if bgr_img is None or bgr_img.size == 0:
            logging.warning("detect_image: 输入图像为空")
            return None

        url = service_url or self.default_service_url
        conf = confidence if confidence is not None else self.default_confidence
        labels = target_labels if target_labels is not None else self.default_labels

        try:
            img_b64, scale, (w, h) = self._encode_payload_image(bgr_img)
        except Exception as err:
            logging.error(f"待推理图像编码失败: {err}")
            return None

        payload = {
            "image_base64": img_b64,
            "threshold": conf,
            "labels": labels if labels else None,
        }

        try:
            started = time.time()
            resp = self.session.post(
                url,
                json=payload,
                headers={"Content-Type": "application/json"},
                timeout=(1.5, self.timeout),
            )
            cost_ms = (time.time() - started) * 1000.0

            if resp.status_code != 200:
                logging.warning(
                    f"AI检测服务响应异常: {resp.status_code} - {resp.text[:120]}"
                )
                self._note_failure(f"HTTP {resp.status_code}")
                return None

            self.reset_failure_state()
            result = resp.json()
            objects = []

            # 兼容自研多种格式包装：data.objects 或 objects
            if isinstance(result, dict):
                data = result.get("data", {})
                if isinstance(data, dict):
                    objects = data.get("objects", [])
                elif isinstance(data, list):
                    objects = data
                if not objects:
                    objects = result.get("objects", [])

            if not objects:
                logging.debug(f"AI检测未发现目标 (耗时 {cost_ms:.1f}ms)")
                return ([], (w, h), cost_ms)

            candidates = []
            for obj in objects:
                obj_label = str(obj.get("label", "")).lower()
                obj_conf = float(obj.get("confidence", 0.0))
                if labels and len(labels) > 0:
                    matched = any(
                        target.lower() in obj_label or obj_label in target.lower()
                        for target in labels
                    )
                    if not matched:
                        continue

                # 提取坐标框：bbox: [x1, y1, x2, y2]
                bbox = obj.get("bbox") or obj.get("rect")
                if not bbox or len(bbox) < 4:
                    continue

                x1, y1, x2, y2 = [float(v) for v in bbox[:4]]
                if scale != 1.0:
                    x1, y1, x2, y2 = [v / scale for v in (x1, y1, x2, y2)]
                if x2 <= x1 or y2 <= y1:
                    continue

                candidates.append({
                    "label": obj_label or "object",
                    "confidence": obj_conf,
                    "bbox": [x1, y1, x2, y2],
                })

            if not candidates:
                logging.debug(f"目标类别未匹配指定的 labels: {labels}")
            return (candidates, (w, h), cost_ms)

        except requests.exceptions.RequestException as err:
            logging.error(f"AI检测请求失败 ({url}): {err}")
            self._note_failure(str(err) or err.__class__.__name__)
            return None
        except Exception as err:
            logging.error(f"AI检测响应处理异常: {err}")
            self._note_failure(f"响应处理异常: {err}")
            return None

    def detect_candidates(
        self,
        bgr_img: np.ndarray,
        service_url: Optional[str] = None,
        target_labels: Optional[List[str]] = None,
        confidence: Optional[float] = None,
    ):
        """返回所有匹配类别的候选目标，供上层做多目标锁定选择。"""
        return self._infer(
            bgr_img=bgr_img,
            service_url=service_url,
            target_labels=target_labels,
            confidence=confidence,
        )

    def detect_image(
        self,
        bgr_img: np.ndarray,
        service_url: Optional[str] = None,
        target_labels: Optional[List[str]] = None,
        confidence: Optional[float] = None,
    ) -> Optional[Tuple[List[int], List[float], Tuple[int, int]]]:
        """
        在 RGB/BGR 图像上执行目标检测，返回最佳目标的 [x1, y1, x2, y2] 坐标框
        保持原语义：按置信度取最高的匹配目标
        :return: (rect_int, rect_float, (width, height)) 或 None
        """
        inferred = self._infer(
            bgr_img=bgr_img,
            service_url=service_url,
            target_labels=target_labels,
            confidence=confidence,
        )
        if not inferred:
            return None

        candidates, (w, h), cost_ms = inferred
        if not candidates:
            return None

        best = max(candidates, key=lambda obj: obj["confidence"])
        rect_int = [int(round(v)) for v in best["bbox"]]
        rect_float = [float(v) for v in best["bbox"]]

        logging.info(
            f"AI检测命中目标: label={best['label']}, conf={best['confidence']:.3f}, bbox={rect_int}, "
            f"原图={int(w)}x{int(h)}, 耗时={cost_ms:.1f}ms"
        )
        return (rect_int, rect_float, (w, h))

    def detect_rtsp(
        self,
        rtsp_url: str,
        service_url: Optional[str] = None,
        target_labels: Optional[List[str]] = None,
        confidence: Optional[float] = None,
    ) -> Optional[Tuple[List[int], List[float], Tuple[int, int]]]:
        """通过 RTSP 地址抓帧并在自研 AI 检测器上执行推理（复用常驻读流缓存）"""
        try:
            frame = CAMERA_HUB.get_frame(
                f"rtsp:{rtsp_url}",
                rtsp_url,
                max_age=float(self.config.get("rtsp_frame_max_age_sec", 3.0)),
                wait_sec=float(self.config.get("rtsp_first_frame_wait_sec", 1.2)),
                capture_fps=float(self.config.get("rtsp_capture_fps", 8)),
            )
            if frame is None:
                logging.warning(f"RTSP 流暂无可用帧: {rtsp_url}")
                return None

            return self.detect_image(
                bgr_img=frame,
                service_url=service_url,
                target_labels=target_labels,
                confidence=confidence,
            )
        except Exception as err:
            logging.error(f"RTSP检测异常 ({rtsp_url}): {err}")
            return None
