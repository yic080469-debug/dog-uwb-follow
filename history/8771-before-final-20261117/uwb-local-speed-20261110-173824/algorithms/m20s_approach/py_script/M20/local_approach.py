import time
from datetime import datetime
import threading
from typing import Union, List, Tuple, Set, Optional

import numpy as np

from base_path import *
from common import logging
from runtime_state import RUNTIME_STATE
from task_status import taskType, taskStatus, get_status_meta
from event_detect_in_rgbd import eventMeasureInRgbd
from event_detect_in_rtsp import eventDetectInRgb
from robot_control_with_axis_cmd import robotControl



class localApproach(object):

    def __init__(self, 
            config:Optional[dict],
            robot_controller: robotControl,
            rgbd_detector: eventMeasureInRgbd,
            rgb_detector: eventDetectInRgb,
        ):
        self.config = config
        # 线程控制器
        self.running_flag = threading.Event()
        self.pause_flag = threading.Event()
        self.running_flag.set()
        self.pause_flag.clear()
        # 机器人控制器
        self.robot_controller = robot_controller
        # 深度相机事件检测器
        self.rgbd_detector:eventMeasureInRgbd = rgbd_detector
        # 枪机事件检测器
        self.rgb_detector:eventDetectInRgb = rgb_detector
        # 初始化任务状态
        self.thread = None
        self._success_confirm = 0
        self._reset_far_approach_state()
        self.reset_task_status()
        # 启动线程
        self.__start()


    def _control_loop(self):
        self.trg_first_lost_time = None
        last_lost_log_ts = 0.0
        while self.running_flag.is_set():
            self.pause_flag.wait()
            if (self.curr_task is None) or (self.curr_task["task_id"] in (None, "")):
                time.sleep(0.1)
                continue

            cycle_started = time.time()
            try:
                # 6.1 获取最新RGBD数据和深度相机内参数据（常驻订阅缓存，非阻塞）
                frame_started = time.time()
                datas_1 = self.rgbd_detector.get_rgbd_and_caminfo()
                frame_wait_ms = (time.time() - frame_started) * 1000.0
                _datas_2 = None
                depth = None
                depth_cam_params = None
                ai_ms = None

                if datas_1:
                    rgb, depth, depth_cam_params = datas_1
                    # 6.2 调用AI服务从相机中检测目标
                    ai_started = time.time()
                    _idx = 0
                    while _idx < self.config.get("ai_try_times", 3):
                        _idx += 1
                        _datas_2 = self.rgb_detector.detect_target_with_ai_img_det(
                            rgb,
                            self.curr_task.get("alg_type"),
                            custom_detector_url=self.curr_task.get("detector_url"),
                            custom_labels=self.curr_task.get("target_labels"),
                            custom_conf=self.curr_task.get("confidence"),
                        )
                        if _datas_2:
                            break
                        if self._ai_failure_threshold_reached():
                            break
                        time.sleep(0.3)
                    ai_ms = (time.time() - ai_started) * 1000.0

                RUNTIME_STATE.update_work(
                    frame_wait_ms=round(frame_wait_ms, 1),
                    ai_ms=round(ai_ms, 1) if ai_ms is not None else None,
                    task_type=taskType.local_approach.value,
                )

                # AI 盒子整机失联时立即中止，避免带着失效检测继续盲转
                if self._abort_if_ai_unavailable():
                    continue
                if not self._task_active():
                    continue

                # 前向/深度相机中成功检测到目标
                if _datas_2 and depth is not None and depth_cam_params is not None:
                    self.trg_first_lost_time = None
                    RUNTIME_STATE.update_work(target_visible=True, lost_sec=0.0)

                    obj_box, obj_box_float, img_sz_wh = _datas_2
                    RUNTIME_STATE.update_vision(
                        visible=True,
                        source="rgbd",
                        bbox=list(obj_box),
                        infer_ms=round(ai_ms, 1) if ai_ms is not None else None,
                    )
                    logging.debug("局部搜寻逼近：前向相机检测到目标，执行位姿计算与逼近")

                    # 6.3 基于彩色框映射到深度图计算目标坐标和方位角
                    _target_labels = self.curr_task.get("target_labels")
                    if isinstance(_target_labels, str):
                        _target_label = _target_labels
                    elif isinstance(_target_labels, (list, tuple)) and len(_target_labels) == 1:
                        _target_label = _target_labels[0]
                    elif _target_labels:
                        # 多类别匹配时无法确定实际命中类别，跳过人体身高先验
                        _target_label = None
                    else:
                        _target_label = self.curr_task.get("alg_type")
                    datas_3 = self.rgbd_detector.calculate_target_positon_with_rgbd_cam(
                        obj_box,
                        depth_cam_params,
                        depth,
                        color_size=(rgb.shape[1], rgb.shape[0]),
                        target_label=_target_label,
                    )
                    # 坐标计算成功
                    if datas_3:
                        (raw_angle_rad, raw_angle_deg), trg, meta = datas_3
                        angle_thresh = float(self.config.get("angle_error_threshold_degree", 15.0))
                        dist_thresh = float(self.config.get("distance_error_threshold_m", 0.5))
                        quality_ok = bool(meta.get("quality_ok"))
                        distance_source = meta.get("distance_source")
                        measured_dist = meta.get("distance_m")
                        confirm_need = max(1, int(self.config.get("success_confirm_frames", 3)))
                        if trg is not None:
                            # 深度已恢复可用，结束远距粗逼近阶段
                            self._reset_far_approach_state(keep_exhausted=True)

                        if abs(raw_angle_deg) > angle_thresh:
                            # 控制机器人旋转对齐目标
                            if not self._task_active():
                                continue
                            self._success_confirm = 0
                            logging.info(f"局部逼近：目标偏航角为 {raw_angle_deg:.1f}°，执行旋转对齐...")
                            self.robot_controller.turn_a_angle_rad(raw_angle_rad, raw_angle_deg)
                            time.sleep(self.config.get("wait_sec_after_robot_cmd", 0.5))
                            continue

                        # 距离完全不可用时禁止盲目前进，等待下一帧重新检测
                        if trg is None:
                            self._success_confirm = 0
                            reason = meta.get("quality_reason") or "距离不可用"
                            if self._try_far_approach(meta, obj_box, img_sz_wh):
                                continue
                            logging.warning(f"局部逼近：无法获得可信距离 ({reason})，保持位置重新检测...")
                            RUNTIME_STATE.note_event(
                                f"距离不可信，暂停推进: {reason}", level="warning"
                            )
                            time.sleep(0.4)
                            continue

                        loc_trg_pnt_x = float(trg[0])

                        if loc_trg_pnt_x > dist_thresh:
                            # 沿 X 轴向前逼近，单步步长进行安全限幅
                            if not self._task_active():
                                continue
                            self._success_confirm = 0
                            step_x = float(np.clip(loc_trg_pnt_x, 0.4, 2.0))
                            if not quality_ok:
                                # 未通过可信度校验时只允许谨慎小步推进
                                step_x = min(
                                    step_x,
                                    float(self.config.get("unverified_move_max_m", 1.0)),
                                )
                            logging.info(
                                f"局部逼近：向前推进 {step_x:.2f} 米 "
                                f"(目标距期望保持点: {loc_trg_pnt_x:.2f}m, 来源: {distance_source}, "
                                f"可信: {'是' if quality_ok else '否'})..."
                            )
                            self.robot_controller.move_a_vector_m((step_x, 0, 0))
                            time.sleep(self.config.get("wait_sec_after_robot_cmd", 0.5))
                            continue

                        if loc_trg_pnt_x < -dist_thresh:
                            # 比期望保持距离更近，仅在高可信测量下后退修正
                            if not self._task_active():
                                continue
                            self._success_confirm = 0
                            if quality_ok and distance_source == "depth":
                                step_back = float(np.clip(loc_trg_pnt_x, -2.0, -0.4))
                                logging.info(
                                    f"局部逼近：目标过近 ({measured_dist:.2f}m < 期望), "
                                    f"后退 {abs(step_back):.2f} 米..."
                                )
                                self.robot_controller.move_a_vector_m((step_back, 0, 0))
                                time.sleep(self.config.get("wait_sec_after_robot_cmd", 0.5))
                            else:
                                logging.warning(
                                    f"局部逼近：测量距离 {measured_dist}m 小于期望，但可信度不足，"
                                    "保持位置并重新测量..."
                                )
                                time.sleep(0.4)
                            continue

                        # 朝向和距离都在阈值内：必须连续多帧确认且距离来源可信
                        if (not quality_ok) or distance_source != "depth":
                            self._success_confirm = 0
                            reason = meta.get("quality_reason") or f"距离来源 {distance_source}"
                            logging.warning(
                                f"局部逼近：距离/航向已进入阈值，但测量未通过可信度校验 "
                                f"({reason})，不判定成功..."
                            )
                            RUNTIME_STATE.update_vision(
                                confirm_frames=0,
                                confirm_required=confirm_need,
                                success_blocked_reason=reason,
                            )
                            time.sleep(0.3)
                            continue

                        self._success_confirm += 1
                        RUNTIME_STATE.update_vision(
                            confirm_frames=self._success_confirm,
                            confirm_required=confirm_need,
                            success_blocked_reason=None,
                        )
                        if self._success_confirm < confirm_need:
                            logging.info(
                                f"局部逼近：距离/航向已在阈值内，连续确认 "
                                f"{self._success_confirm}/{confirm_need}..."
                            )
                            time.sleep(0.2)
                            continue

                        # 机器人的朝向和距离都已经在阈值范围内，逼近成功，停止任务
                        self.curr_task.update({
                            "status": taskStatus.local_approach_succcess.value,
                            "stop_time": datetime.strftime(datetime.now(), "%Y-%m-%d %H:%M:%S"),
                        })
                        RUNTIME_STATE.note_status(
                            taskStatus.local_approach_succcess.value,
                            get_status_meta(taskStatus.local_approach_succcess.value)["desc"],
                            self.curr_task.get("task_id"),
                        )
                        RUNTIME_STATE.note_event(
                            f"已到达期望距离 {self.curr_task.get('expect_distance_m')}m "
                            f"(实测 {measured_dist:.2f}m, 连续 {confirm_need} 帧确认)，逼近成功",
                            level="success",
                        )
                        logging.info("*" * 100)
                        logging.info(
                            f"局部搜寻逼近：已到达期望保持距离 (实测 {measured_dist:.2f}m, "
                            f"来源 {distance_source}, 连续 {confirm_need} 帧确认)，逼近成功！"
                        )
                        logging.info("*" * 100)
                        self.__pause_thread()
                        continue
                    # 坐标计算失败
                    else:
                        if not self._task_active():
                            continue
                        self._success_confirm = 0
                        step_m = float(self.config.get("approach_try_move_m", 1.0))
                        logging.info(f"局部搜寻逼近：坐标计算未收敛，尝试向前推进 {step_m} 米...")
                        self.robot_controller.move_a_vector_m((step_m, 0, 0))
                        time.sleep(self.config.get("wait_sec_after_robot_cmd", 0.5))
                        continue

                # 前向相机未检测到目标，转入三视角广角相机检测
                else:
                    self._success_confirm = 0
                    self._reset_far_approach_state()
                    RUNTIME_STATE.mark_vision_lost("前向深度相机未检出目标，转入广角盲区搜寻")
                    _idx = 0
                    flag_41, flag_42, datas_4 = None, None, None
                    while _idx < self.config.get("ai_try_times", 3):
                        _idx += 1
                        flag_41, flag_42, datas_4 = self.rgb_detector.detect_target_with_ai_trig_det(
                            alg_type=self.curr_task.get("alg_type"),
                            custom_detector_url=self.curr_task.get("detector_url"),
                            custom_labels=self.curr_task.get("target_labels"),
                            custom_conf=self.curr_task.get("confidence"),
                        )
                        if (flag_41 is not None) and (flag_42 is not None):
                            break
                        if self._ai_failure_threshold_reached():
                            break
                        time.sleep(0.3)

                    if self._abort_if_ai_unavailable():
                        continue
                    if not self._task_active():
                        continue

                    # 枪机中检测到目标
                    if (flag_41 is not None) and (flag_42 is not None):
                        self.trg_first_lost_time = None
                        RUNTIME_STATE.update_work(target_visible=True, lost_sec=0.0)
                        angle_rad, angle_deg = flag_41, flag_42
                        logging.info(f"局部搜寻逼近：广角枪机捕获目标，偏航角: {angle_deg:.1f}°")

                        angle_thresh = float(self.config.get("angle_error_threshold_degree", 15.0))
                        if abs(angle_deg) > angle_thresh:
                            # 如果角度偏差大，就执行转向
                            if not self._task_active():
                                continue
                            logging.info(f"局部逼近：广角偏角偏差较大 ({angle_deg:.1f}°)，执行机身旋转对齐...")
                            self.robot_controller.turn_a_angle_rad(angle_rad, angle_deg)
                        else:
                            # 如果角度偏差小，就执行移动
                            if not self._task_active():
                                continue
                            step_m = float(self.config.get("approach_try_move_m", 1.0))
                            logging.info(f"局部逼近：航向基本对准，底盘向前推进 {step_m} 米...")
                            self.robot_controller.move_a_vector_m((step_m, 0, 0))

                        time.sleep(self.config.get("wait_sec_after_robot_cmd", 0.5))
                        continue

                    # 枪机中未检测到目标
                    else:
                        if self.trg_first_lost_time is None:
                            self.trg_first_lost_time = time.time()
                        lost_sec = time.time() - self.trg_first_lost_time
                        lost_timeout = float(self.config["target_lost_time_threshold"])
                        RUNTIME_STATE.update_work(
                            target_visible=False,
                            lost_sec=round(lost_sec, 1),
                            lost_timeout=round(lost_timeout, 1),
                        )
                        if lost_sec > lost_timeout:
                            # 搜寻失败，且超时，设置状态，暂停线程
                            self.curr_task.update({
                                "status": taskStatus.local_approach_failed.value,
                                "stop_time": datetime.strftime(datetime.now(), "%Y-%m-%d %H:%M:%S")
                            })
                            RUNTIME_STATE.note_status(
                                taskStatus.local_approach_failed.value,
                                get_status_meta(taskStatus.local_approach_failed.value)["desc"],
                                self.curr_task.get("task_id"),
                            )
                            RUNTIME_STATE.note_event(
                                f"目标丢失超过 {lost_timeout:.0f}s，局部逼近任务失败", level="error"
                            )
                            logging.warning("*" * 100)
                            logging.warning(f"局部搜寻逼近：目标丢失 {lost_sec:.1f}s 超过阈值，停止任务")
                            logging.warning("*" * 100)
                            self.__pause_thread()
                            self.trg_first_lost_time = None
                        else:
                            # 通过小角度旋转避开视觉死角，日志每 5s 最多输出一次
                            if time.time() - last_lost_log_ts >= 5.0:
                                last_lost_log_ts = time.time()
                                logging.warning(
                                    f"局部搜寻逼近：目标丢失 {lost_sec:.1f}s/{lost_timeout:.0f}s，"
                                    f"旋转 {self.config['local_search_try_angle_degree']}° 避开视觉死角"
                                )
                            if not self._task_active():
                                continue
                            angle_deg = self.config["local_search_try_angle_degree"]
                            angle_rad = np.radians(angle_deg)
                            # 盲区扫描按配置角度整步旋转，不套用逼近时的 20°~34° 限幅
                            self.robot_controller.turn_a_angle_rad(angle_rad, angle_deg, clamp=False)
                            time.sleep(self.config["wait_sec_after_robot_cmd"])
            except Exception as loop_err:
                logging.exception(f"局部逼近控制循环执行异常: {loop_err}")
                time.sleep(0.5)
            finally:
                RUNTIME_STATE.update_work(
                    loop_ms=round((time.time() - cycle_started) * 1000.0, 1)
                )


    def _reset_far_approach_state(self, keep_exhausted: bool = False):
        self._far_steps = 0
        self._far_started_ts = None
        self._far_stable_frames = 0
        self._far_last_bbox_h = None
        self._far_no_gain_steps = 0
        if not keep_exhausted:
            self._far_exhausted = False


    def _try_far_approach(self, meta: dict, obj_box, img_sz_wh) -> bool:
        """深度超量程无回波时的远距粗逼近：稳定检测 + 航向对准 + 小步限幅"""
        if not bool(self.config.get("far_approach_enabled", False)):
            return False
        if self._far_exhausted:
            return False
        reason = str(meta.get("quality_reason") or "")
        if "深度 ROI 无有效像素" not in reason:
            self._far_stable_frames = 0
            return False
        if meta.get("distance_source") != "unavailable":
            return False
        if not self._task_active():
            return False

        angle_thresh = float(self.config.get("angle_error_threshold_degree", 15.0))
        yaw_error = meta.get("yaw_error_deg")
        if (yaw_error is None) or (abs(float(yaw_error)) > angle_thresh):
            self._far_stable_frames = 0
            return False

        try:
            bbox_h = float(obj_box[3]) - float(obj_box[1])
            frame_h = float(img_sz_wh[1]) if img_sz_wh else 0.0
        except Exception:
            return False
        if frame_h <= 0:
            return False
        height_ratio = bbox_h / frame_h
        max_height_ratio = float(self.config.get("far_approach_max_bbox_height_ratio", 0.25))
        if height_ratio > max_height_ratio:
            # 目标框已足够大，说明距离不远，禁止盲进
            self._far_stable_frames = 0
            return False

        need_frames = max(1, int(self.config.get("far_approach_require_frames", 3)))
        self._far_stable_frames += 1
        if self._far_stable_frames < need_frames:
            return False

        now = time.time()
        if self._far_started_ts is None:
            self._far_started_ts = now
        max_steps = max(1, int(self.config.get("far_approach_max_steps", 6)))
        max_sec = float(self.config.get("far_approach_max_sec", 45.0))
        if (self._far_steps >= max_steps) or ((now - self._far_started_ts) >= max_sec):
            self._far_exhausted = True
            logging.warning(
                f"局部逼近：远距粗逼近已达上限（{self._far_steps} 步 / "
                f"{now - self._far_started_ts:.0f}s），停止盲进并原地重试"
            )
            RUNTIME_STATE.note_event("远距粗逼近达上限，停止盲进", level="warning")
            return False

        min_gain = float(self.config.get("far_approach_min_height_gain", 0.02))
        if self._far_last_bbox_h is not None:
            if bbox_h < self._far_last_bbox_h * (1.0 + min_gain):
                self._far_no_gain_steps += 1
            else:
                self._far_no_gain_steps = 0
            if self._far_no_gain_steps >= 2:
                self._far_exhausted = True
                logging.warning(
                    "局部逼近：连续两步目标框未变大，判断未接近目标，停止远距粗逼近"
                )
                RUNTIME_STATE.note_event("远距粗逼近未接近目标，已停止", level="warning")
                return False

        step_m = float(self.config.get("far_approach_step_m", 1.0))
        self._far_steps += 1
        self._far_last_bbox_h = bbox_h
        logging.info(
            f"局部逼近：深度无回波且目标稳定，远距粗逼近第 {self._far_steps}/{max_steps} 步，"
            f"向前 {step_m:.2f}m (框高 {bbox_h:.0f}px, 偏航 {float(yaw_error):.1f}°)"
        )
        RUNTIME_STATE.note_event(
            f"远距粗逼近 {self._far_steps}/{max_steps}：前进 {step_m:.2f}m", level="action"
        )
        self.robot_controller.move_a_vector_m((step_m, 0, 0))
        time.sleep(
            float(self.config.get("wait_sec_after_robot_cmd", 0.5))
            + float(self.config.get("far_approach_settle_sec", 0.8))
        )
        return True


    def _task_active(self) -> bool:
        """任务仍在运行且未被手动中止/暂停"""
        status = self.curr_task.get("status") if self.curr_task else None
        return (
            self.pause_flag.is_set()
            and (self.curr_task is not None)
            and (self.curr_task.get("task_id") not in (None, ""))
            and status in (
                taskStatus.local_approach_running,
                taskStatus.local_approach_running.value,
            )
        )

    def _ai_failure_threshold_reached(self) -> bool:
        threshold = max(1, int(self.config.get("detector_failure_threshold", 3)))
        return self.rgb_detector.detector_client.consecutive_failures >= threshold

    def _abort_if_ai_unavailable(self) -> bool:
        """AI 检测服务连续失败达到阈值时自动中止任务，交给上层人工重启"""
        if not self._task_active():
            return False
        if not self._ai_failure_threshold_reached():
            return False

        failures = self.rgb_detector.detector_client.consecutive_failures
        reason = self.rgb_detector.detector_client.last_failure_reason or "未知错误"
        self.curr_task.update({
            "status": taskStatus.local_approach_failed.value,
            "stop_time": datetime.strftime(datetime.now(), "%Y-%m-%d %H:%M:%S"),
        })
        RUNTIME_STATE.note_status(
            taskStatus.local_approach_failed.value,
            get_status_meta(taskStatus.local_approach_failed.value)["desc"],
            self.curr_task.get("task_id"),
        )
        RUNTIME_STATE.note_event(
            f"AI 检测服务连续 {failures} 次不可用（{reason}），任务自动中止", level="error"
        )
        logging.error("*" * 100)
        logging.error(
            f"局部搜寻逼近：AI 检测服务连续 {failures} 次不可用 ({reason})，自动中止任务"
        )
        logging.error("*" * 100)
        self.__pause_thread()
        self.rgb_detector.detector_client.reset_failure_state()
        return True


    def __start(self, ):
        """创建并启动线程"""
        if (not hasattr(self, "thread")) or (not self.thread):
            logging.info("")
            logging.info("*"*100)
            logging.info("局部搜寻逼近：创建并启动线程，设置为待机状态")
            self.trg_first_lost_time = None
            self.thread = threading.Thread(target=self._control_loop, daemon=True)
            self.pause_flag.clear()
            self.running_flag.set()
            self.thread.start()
            logging.info("*"*100)
            logging.info("")
        else:
            logging.info("")
            logging.info("*"*100)
            self.trg_first_lost_time = None
            self.pause_flag.clear()
            self.running_flag.set()
    def start(self):
        """公共启动线程接口"""
        return self.__start()

    # 暂未在业务中用到
    def __stop(self, ):
        if self.thread:
            self.robot_controller.stop()
            self.running_flag.clear()
            self.pause_flag.set()
            self.thread.join()
            self.reset_task_status()
            logging.info("")
            logging.info("*"*100)
            logging.info("局部搜寻逼近：停止线程")
            logging.info("*"*100)
            logging.info("")
        else:
            self.reset_task_status()
            logging.info("")
            logging.info("*"*100)
            logging.info("局部搜寻逼近：线程已停止，不需再次停止")
            logging.info("*"*100)
            logging.info("")


    def __pause_thread(self, ):
        """暂停线程，切换到待机状态"""
        self.pause_flag.clear()
        self.trg_first_lost_time = None
        self._reset_far_approach_state()
        self.rgb_detector.reset_target_lock("任务暂停")
        self.robot_controller.stop()
        self.robot_controller.end_assist_session()
        logging.info("")
        logging.info("*"*100)
        logging.info("局部搜寻逼近：暂停线程，切换到待机状态")
        logging.info("*"*100)
        logging.info("")


    def suspend_task(self, ):
        """中止任务，切换到待机状态"""
        logging.info("")
        logging.info("*"*100)
        if self.curr_task["task_id"] in (None, ""):
            logging.info("局部搜寻逼近：中止任务，当前没有正在运行的任务")
            ret = False
        else:
            self.curr_task.update({
                "status": taskStatus.local_approach_suspend.value,
                "stop_time": datetime.strftime(datetime.now(), "%Y-%m-%d %H:%M:%S"),
            })
            self.pause_flag.clear()
            self.trg_first_lost_time = None
            self._success_confirm = 0
            self._reset_far_approach_state()
            self.rgb_detector.reset_target_lock("任务中止")
            self.robot_controller.stop()
            self.robot_controller.end_assist_session()
            RUNTIME_STATE.note_status(
                taskStatus.local_approach_suspend.value,
                get_status_meta(taskStatus.local_approach_suspend.value)["desc"],
                self.curr_task.get("task_id"),
            )
            RUNTIME_STATE.note_event("任务被手动中止", level="warning")
            RUNTIME_STATE.mark_vision_lost("任务中止，视觉闭环已停止")
            logging.info("局部搜寻逼近：中止任务，切换到待机状态")
            ret = True
        logging.info("*"*100)
        logging.info("")
        return ret


    # 暂未在业务中用到
    def __resume_thread(self, ):
        """恢复线程，切换到搜寻逼近状态"""
        self.pause_flag.set()
        self.trg_first_lost_time = None
        logging.info("")
        logging.info("*"*100)
        logging.info("局部搜寻逼近：恢复线程，切换到搜寻逼近状态")
        logging.info("*"*100)
        logging.info("")


    def start_task(
        self,
        task_id: Union[int, str],
        alg_type: str = "person",
        detector_url: Optional[str] = None,
        target_labels: Optional[List[str]] = None,
        confidence: Optional[float] = None,
        expect_distance_m: Optional[float] = None,
    ):
        """启动任务，切换到局部逼近状态"""
        logging.info("")
        logging.info("*" * 100)
        if self.is_task_running():
            logging.info("局部搜寻逼近：启动任务，当前有任务正在运行，无法开启新的任务")
            ret = False
        else:
            if expect_distance_m is not None:
                self.config["expect_distance_m"] = float(expect_distance_m)

            self.curr_task = {
                "task_id": task_id,
                "task_type": taskType.local_approach.value,
                "status": taskStatus.local_approach_running.value,
                "start_time": datetime.strftime(datetime.now(), "%Y-%m-%d %H:%M:%S"),
                "stop_time": "",
                "alg_type": alg_type,
                "detector_url": detector_url,
                "target_labels": target_labels,
                "confidence": confidence,
                "expect_distance_m": self.config.get("expect_distance_m"),
            }
            self._success_confirm = 0
            self.rgb_detector.reset_target_lock("新任务启动")
            self.rgb_detector.detector_client.reset_failure_state()
            RUNTIME_STATE.reset_for_task(task_id, self.curr_task.get("expect_distance_m"))
            RUNTIME_STATE.note_status(
                taskStatus.local_approach_running.value,
                get_status_meta(taskStatus.local_approach_running.value)["desc"],
                task_id,
            )
            self.pause_flag.set()
            self.trg_first_lost_time = None
            self._reset_far_approach_state()
            ret = True
        logging.info("*" * 100)
        logging.info("")
        return ret


    def is_task_running(self, ):
        return self.running_flag.is_set() and self.pause_flag.is_set() and (
            self.curr_task["status"] in (
                taskStatus.global_search_running.value,
                taskStatus.local_approach_running.value,
        ))


    def reset_task_status(self, ):
        # 重置任务状态
        self.trg_first_lost_time = None
        self._reset_far_approach_state()
        self.curr_task = {
            "task_id": None,
            "task_type": taskType.local_approach.value,
            "status": taskStatus.waiting.value,
            "start_time": "",
            "stop_time": "",
            "alg_type": None,
        }


    def get_task_status(self, ):
        return self.curr_task



if __name__=="__main__":

    from event_detect_in_rgbd import test_3
    from common import read_yaml
    config = read_yaml(os.path.join(cfg_dir, "M20.yaml"))
    alg_type = "unlicensedBusinessVendor"
    # test_3(config, alg_type)



    rgbd_detector = eventMeasureInRgbd(config)
    rgb_detector = eventDetectInRgb(config)

    robot_controller = robotControl(config)
    ctrl = localApproach(
        config, 
        robot_controller,
        rgbd_detector,
        rgb_detector,
    )
    ctrl.reset_task_status()
    ctrl.start_task(1, "unlicensedBusinessVendor")
    import time
    time.sleep(1000)




