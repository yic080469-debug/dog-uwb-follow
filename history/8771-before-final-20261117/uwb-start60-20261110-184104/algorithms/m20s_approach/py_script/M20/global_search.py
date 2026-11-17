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
from local_approach import localApproach
from robot_control_with_axis_cmd import robotControl



class globalSearch(object):
    def __init__(self, 
            config:Optional[dict],
            robot_controller: robotControl,
            rgbd_detector: eventMeasureInRgbd,
            rgb_detector: eventDetectInRgb,
            local_approacher:localApproach,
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
        # 局部逼近器
        self.local_approacher = local_approacher
        # 初始化任务状态
        self.thread = None
        self.last_rotate_ts = 0.0
        self.sweep_rotated_deg = 0.0
        self.reset_task_status()


    def _control_loop(self):
        while self.running_flag.is_set():
            cycle_started = time.time()
            try:
                self.pause_flag.wait()
                if (self.curr_task is None) or (self.curr_task["task_id"] in (None, "")):
                    time.sleep(0.1)
                    continue

                # 6.6 从三个枪机中检测目标
                self.rgb_detector.get_channels()
                _idx = 0
                flag_41, flag_42 = None, None
                datas_4 = None
                while _idx < self.config["ai_try_times"]:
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
                    time.sleep(0.2)

                if self._abort_if_ai_unavailable():
                    continue
                if not self._task_active():
                    continue

                # 枪机中检测到目标
                if (flag_41 is not None) and (flag_42 is not None):
                    RUNTIME_STATE.update_work(target_visible=True)
                    if datas_4:
                        cam_pos, rect, sz_wh = datas_4
                        RUNTIME_STATE.update_vision(
                            visible=True,
                            source=cam_pos,
                            bbox=list(rect),
                            yaw_error_deg=round(flag_42, 2),
                            distance_m=None,
                        )
                    RUNTIME_STATE.note_status(
                        taskStatus.global_search_success.value,
                        get_status_meta(taskStatus.global_search_success.value)["desc"],
                        self.curr_task.get("task_id"),
                    )
                    # 获取机器人当前位置 (兼容 M20S 底盘运控)
                    logging.info("*"*100)
                    logging.info("\n")
                    logging.info("全局搜寻：发现目标，准备控制底盘对齐并切入局部逼近")
                    res = None
                    if hasattr(self.robot_controller, "_request_status"):
                        try:
                            res = self.robot_controller._request_status()
                        except Exception as err:
                            logging.warning(f"查询机器人状态失败: {err}")

                    if res:
                        pos_x, pos_y, pos_z, yaw_rad = res
                        self.curr_task.update({
                            "robot_location": {
                                "pos_x": pos_x,
                                "pos_y": pos_y,
                                "pos_z": pos_z,
                                "yaw_rad": yaw_rad,
                            },
                            "status": taskStatus.global_search_success,
                            "stop_time": datetime.strftime(datetime.now(), "%Y-%m-%d %H:%M:%S"),
                        })
                        logging.info(f"全局搜寻：发现目标，底盘状态: pos_x={pos_x}, pos_y={pos_y}, pos_z={pos_z}, yaw_rad={yaw_rad}")
                    else:
                        self.curr_task.update({
                            "robot_location": None,
                            "status": taskStatus.global_search_success,
                            "stop_time": datetime.strftime(datetime.now(), "%Y-%m-%d %H:%M:%S"),
                        })
                    logging.info("全局搜寻：发现目标，但查询机器人状态失败")
                    logging.info("*"*100)
                    logging.info("\n")

                    # 是否在全局搜索一旦成功后就强制停止机器人运动并切入局部逼近
                    if self.config["is_switch_to_local_mode_once_global_search_success"]:
                        self.robot_controller.cancel_nav_task()
                        time.sleep(self.config["wait_sec_after_robot_cmd"])
                        # 如果目标位于侧面视角（偏航角偏差超过阈值），先转向使机头和正前深度相机对准目标
                        angle_thresh = float(self.config.get("angle_error_threshold_degree", 15.0))
                        if abs(flag_42) > angle_thresh:
                            logging.info(f"全局搜寻：目标偏航角为 {flag_42:.1f}°，先旋转底盘对齐目标方向...")
                            self.robot_controller.turn_a_angle_rad(flag_41, flag_42)
                            time.sleep(self.config["wait_sec_after_robot_cmd"])

                        self.pause_thread()
                        started = self.local_approacher.start_task(
                            task_id=self.curr_task["task_id"],
                            alg_type=self.curr_task.get("alg_type", "person"),
                            detector_url=self.curr_task.get("detector_url"),
                            target_labels=self.curr_task.get("target_labels"),
                            confidence=self.curr_task.get("confidence"),
                            expect_distance_m=self.curr_task.get("expect_distance_m"),
                        )
                        if not started:
                            logging.warning("全局搜寻：切入局部逼近失败，恢复常规模式")
                            self.robot_controller.end_assist_session()
                    else:
                        time.sleep(0.1)
                        continue

                # 枪机中未检测到目标
                else:
                    RUNTIME_STATE.update_work(target_visible=False)
                    self._rotate_blind_step()
            except Exception as loop_err:
                logging.exception(f"全局搜寻控制循环执行异常: {loop_err}")
                time.sleep(1.0)
            finally:
                RUNTIME_STATE.update_work(
                    loop_ms=round((time.time() - cycle_started) * 1000.0, 1)
                )


    def _task_active(self) -> bool:
        status = self.curr_task.get("status") if self.curr_task else None
        return (
            self.pause_flag.is_set()
            and (self.curr_task is not None)
            and (self.curr_task.get("task_id") not in (None, ""))
            and status in (
                taskStatus.global_search_running,
                taskStatus.global_search_running.value,
            )
        )

    def _ai_failure_threshold_reached(self) -> bool:
        threshold = max(1, int(self.config.get("detector_failure_threshold", 3)))
        return self.rgb_detector.detector_client.consecutive_failures >= threshold

    def _abort_if_ai_unavailable(self) -> bool:
        """AI 检测服务连续失败达到阈值时自动中止，避免依赖失效检测盲扫"""
        if not self._task_active():
            return False
        if not self._ai_failure_threshold_reached():
            return False

        failures = self.rgb_detector.detector_client.consecutive_failures
        reason = self.rgb_detector.detector_client.last_failure_reason or "未知错误"
        self.curr_task.update({
            "status": taskStatus.global_search_suspend.value,
            "stop_time": datetime.strftime(datetime.now(), "%Y-%m-%d %H:%M:%S"),
        })
        RUNTIME_STATE.note_status(
            taskStatus.global_search_suspend.value,
            get_status_meta(taskStatus.global_search_suspend.value)["desc"],
            self.curr_task.get("task_id"),
        )
        RUNTIME_STATE.note_event(
            f"AI 检测服务连续 {failures} 次不可用（{reason}），全局搜寻自动中止", level="error"
        )
        logging.error("*" * 100)
        logging.error(
            f"全局搜寻：AI 检测服务连续 {failures} 次不可用 ({reason})，自动中止任务"
        )
        logging.error("*" * 100)
        self.robot_controller.stop()
        self.robot_controller.end_assist_session()
        self.pause_thread()
        self.rgb_detector.detector_client.reset_failure_state()
        return True


    def _rotate_blind_step(self):
        """三路广角均未发现目标时盲扫：每步固定 45°，累计转满 180° 为一轮"""
        if not bool(self.config.get("global_search_rotate_on_miss", True)):
            time.sleep(0.5)
            return
        interval = float(self.config.get("global_search_rotate_interval_sec", 1.0))
        now = time.time()
        if now - self.last_rotate_ts < interval:
            time.sleep(0.5)
            return
        if not self.pause_flag.is_set():
            return
        self.last_rotate_ts = now

        step_deg = float(self.config.get("local_search_try_angle_degree", 45.0))
        sweep_deg = float(self.config.get("global_search_sweep_angle_degree", 180.0))
        if self.sweep_rotated_deg >= sweep_deg - 0.01:
            logging.warning(f"全局搜寻：本轮 {sweep_deg:.0f}° 盲扫未发现目标，开始下一轮盲扫")
            RUNTIME_STATE.note_event(
                f"已完成 {sweep_deg:.0f}° 盲扫未发现目标，继续下一轮", level="warning"
            )
            self.sweep_rotated_deg = 0.0

        turn_deg = min(step_deg, sweep_deg - self.sweep_rotated_deg)
        self.sweep_rotated_deg += turn_deg
        logging.warning(
            f"全局搜寻：三路相机均未发现目标，盲扫旋转 {turn_deg:.0f}°"
            f"（本轮 {self.sweep_rotated_deg:.0f}°/{sweep_deg:.0f}°）"
        )
        RUNTIME_STATE.note_event(
            f"未发现目标，盲扫 {turn_deg:.0f}°（{self.sweep_rotated_deg:.0f}°/{sweep_deg:.0f}°）",
            level="action",
        )
        # 盲扫按 45° 整步旋转，不套用逼近时的 20°~34° 限幅
        self.robot_controller.turn_a_angle_rad(float(np.radians(turn_deg)), turn_deg, clamp=False)
        time.sleep(self.config.get("wait_sec_after_robot_cmd", 0.5))


    def start(self, ):
        """创建并启动线程"""
        if (not hasattr(self, "thread")) or (not self.thread):
            logging.info("\n")
            logging.info("*"*100)
            logging.info("全局搜寻：创建并启动线程，设置为待机状态")
            self.thread = threading.Thread(target=self._control_loop, daemon=True)
            self.pause_flag.clear()
            self.running_flag.set()
            self.thread.start()
            logging.info("*"*100)
            logging.info("\n")
        else:
            logging.info("\n")
            logging.info("*"*100)
            self.pause_flag.clear()
            self.running_flag.set()
            logging.info("全局搜寻：线程已启动，不需再次启动，设置为待机状态")
            logging.info("*"*100)
            logging.info("\n")
            

    # 暂未在业务中用到
    def stop(self, ):
        if self.thread:
            self.running_flag.clear()
            self.pause_flag.set()
            self.thread.join()
            self.reset_task_status()
            logging.info("\n")
            logging.info("*"*100)
            logging.info("全局搜寻：停止线程")
            logging.info("*"*100)
            logging.info("\n")
        else:
            self.reset_task_status()
            logging.info("\n")
            logging.info("*"*100)
            logging.info("全局搜寻：线程已停止，不需再次停止")
            logging.info("*"*100)
            logging.info("\n")


    def pause_thread(self, ):
        """暂停线程，切换到待机状态"""
        self.pause_flag.clear()
        self.rgb_detector.reset_target_lock("全局搜寻暂停")
        logging.info("\n")
        logging.info("*"*100)
        logging.info("全局搜寻：暂停线程，切换到待机状态")
        logging.info("*"*100)
        logging.info("\n")


    def suspend_task(self, ):
        """中止任务，切换到待机状态"""
        logging.info("\n")
        logging.info("*"*100)
        if self.curr_task["task_id"] in (None, ""):
            logging.info("全局搜寻：中止任务失败，当前没有正在运行的任务")
            ret = False
        else:
            self.curr_task.update({
                "status": taskStatus.global_search_suspend,
                "stop_time": datetime.strftime(datetime.now(), "%Y-%m-%d %H:%M:%S"),
            })
            self.pause_flag.clear()
            self.rgb_detector.reset_target_lock("全局搜寻中止")
            self.robot_controller.end_assist_session()
            RUNTIME_STATE.note_status(
                taskStatus.global_search_suspend.value,
                get_status_meta(taskStatus.global_search_suspend.value)["desc"],
                self.curr_task.get("task_id"),
            )
            RUNTIME_STATE.note_event("全局搜寻任务被手动中止", level="warning")
            RUNTIME_STATE.mark_vision_lost("任务中止，全局搜寻已停止")
            logging.info("全局搜寻：中止任务成功，切换到待机状态")
            ret = True
        logging.info("*"*100)
        logging.info("\n")
        return ret


    # 暂未在业务中用到
    def resume_thread(self, ):
        """恢复线程，切换到全局搜寻状态"""
        self.pause_flag.set()
        logging.info("\n")
        logging.info("*"*100)
        logging.info("全局搜寻：恢复线程，切换到全局搜寻状态")
        logging.info("*"*100)
        logging.info("\n")


    def start_task(
        self,
        task_id: Union[int, str],
        alg_type: str = "person",
        detector_url: Optional[str] = None,
        target_labels: Optional[List[str]] = None,
        confidence: Optional[float] = None,
        expect_distance_m: Optional[float] = None,
    ):
        """启动任务，切换到全局搜寻状态"""
        logging.info("\n")
        logging.info("*"*100)
        if self.is_task_running():
            logging.info("全局搜寻：启动失败，当前有任务正在运行，无法开启新的任务")
            ret = False
        else:
            self.curr_task = {
                "task_id": task_id,
                "task_type": taskType.global_search,
                "status": taskStatus.global_search_running,
                "start_time": datetime.strftime(datetime.now(), "%Y-%m-%d %H:%M:%S"),
                "stop_time": "",
                "alg_type": alg_type,
                "detector_url": detector_url,
                "target_labels": target_labels,
                "confidence": confidence,
                "expect_distance_m": expect_distance_m,
            }
            self.rgb_detector.reset_target_lock("全局搜寻任务启动")
            self.rgb_detector.detector_client.reset_failure_state()
            RUNTIME_STATE.reset_for_task(task_id, expect_distance_m)
            RUNTIME_STATE.note_status(
                taskStatus.global_search_running.value,
                get_status_meta(taskStatus.global_search_running.value)["desc"],
                task_id,
            )
            self.pause_flag.set()
            self.last_rotate_ts = 0.0
            self.sweep_rotated_deg = 0.0
            logging.info("全局搜寻：启动成功，切换到全局搜寻状态")
            ret = True
        logging.info("*"*100)
        logging.info("\n")
        return ret


    def is_task_running(self, ):
        return self.running_flag.is_set() and self.pause_flag.is_set()


    def reset_task_status(self, ):
        # 重置任务状态
        self.curr_task = {
            "task_id": None,
            "task_type": taskType.global_search,
            "status": taskStatus.waiting,
            "start_time": "",
            "stop_time": "",
            "alg_type": None,
            "detector_url": None,
            "target_labels": None,
            "confidence": None,
            "expect_distance_m": None,
        }


    def get_task_status(self, ):
        return self.curr_task



