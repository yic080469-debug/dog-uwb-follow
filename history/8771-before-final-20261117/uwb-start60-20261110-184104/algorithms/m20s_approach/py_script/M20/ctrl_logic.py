"""总的控制逻辑，控制局部逼近和全局搜寻两种任务状态"""

import time
from datetime import datetime
import threading
from typing import Union, List, Tuple, Set, Optional

import numpy as np

from base_path import *
from common import logging
from robot_control_with_axis_cmd import robotControl
from global_search import globalSearch
from local_approach import localApproach
from task_status import taskType, taskStatus
from event_detect_in_rgbd import eventMeasureInRgbd
from event_detect_in_rtsp import eventDetectInRgb


class ControlService(object):
    """控制服务类，负责管理机器人的两种任务模式：全局搜寻和局部逼近"""
    
    class status:
        """内部状态类，定义控制服务的状态"""
        waiting = "0" # 待机状态

    def __init__(self, config:Optional[dict]):
        """
        初始化控制服务
        
        Args:
            config: 配置参数字典，包含机器人、相机等配置信息
        """
        self.config = config

        # 初始化机器人控制器
        logging.info("\n")
        logging.info("正在启动机器人控制器……")
        self.robot_controller = robotControl(self.config)  # 创建机器人控制实例
        logging.info("机器人控制器已启动。")
        logging.info("\n")

        # 初始化深度相机事件检测器
        logging.info("\n")
        logging.info("正在启动深度相机事件检测器……")
        self.rgbd_detector = eventMeasureInRgbd(self.config)  # 创建RGB-D相机检测器实例
        logging.info("深度相机事件检测器已启动。")

        # 初始化枪机（普通RGB相机）事件检测器
        logging.info("\n")
        logging.info("正在启动枪机事件检测器……")
        self.rgb_detector = eventDetectInRgb(self.config)  # 创建RGB相机检测器实例
        logging.info("枪机事件检测器已启动。")
        logging.info("\n")

        # 创建局部逼近器实例，负责精确接近目标任务
        self.local_approacher = localApproach(
            self.config, 
            self.robot_controller,   # 传入机器人控制器
            self.rgbd_detector,       # 传入深度相机检测器
            self.rgb_detector,         # 传入RGB相机检测器
        )

        # 创建全局搜寻器实例，负责大范围搜索任务
        self.global_searcher = globalSearch(
            self.config, 
            self.robot_controller,  # 传入机器人控制器
            self.rgbd_detector,      # 传入深度相机检测器
            self.rgb_detector,        # 传入RGB相机检测器
            self.local_approacher,   # 传入局部逼近器
        )
        
        # 初始化任务状态
        self.reset_task()
        
        # 启动全局搜寻器线程，使其在后台运行
        self.global_searcher.start()
        
        # 启动局部逼近器线程，使其在后台运行
        self.local_approacher.start()

    def reset_task(self):
        """重置当前任务状态，清空任务类型和ID"""
        self.curr_task_type = None  # 当前任务类型
        self.curr_task_id = None     # 当前任务ID

    def is_task_running(self):
        """
        检查是否有任务正在运行
        
        Returns:
            bool: 如果全局搜寻或局部逼近中有任务正在运行，返回True
        """
        return self.global_searcher.is_task_running() or self.local_approacher.is_task_running()

    def _end_assist_session(self):
        """任务未成功启动或已结束时，恢复常规模式交还手柄"""
        try:
            if hasattr(self, 'robot_controller') and self.robot_controller:
                self.robot_controller.end_assist_session()
        except Exception as err:
            logging.warning(f"恢复常规模式异常: {err}")

    def start_task(
        self,
        task_type: Union[int, str],
        task_id: Union[str, int],
        alg_type: str = "person",
        detector_url: Optional[str] = None,
        target_labels: Optional[List[str]] = None,
        confidence: Optional[float] = None,
        expect_distance_m: Optional[float] = None,
    ):
        # 任务启动前准备：确保站立就绪，并进入算法辅助模式会话（仅切换一次）
        try:
            if hasattr(self, 'robot_controller') and self.robot_controller:
                self.robot_controller.ensure_stand_and_ready()
                self.robot_controller.begin_assist_session()
                logging.info("任务启动：底盘已进入辅助模式会话")
        except Exception as e:
            logging.warning(f"任务启动前辅助模式设置异常: {e}")

        # 兼容 int(1), str("1"), Enum, 以及小写字符串
        task_str = str(task_type.value if hasattr(task_type, "value") else task_type).strip().lower()
        if task_str in ("1", "global_search", "globalsearch"):
            if self.global_searcher.start_task(
                task_id=task_id,
                alg_type=alg_type,
                detector_url=detector_url,
                target_labels=target_labels,
                confidence=confidence,
                expect_distance_m=expect_distance_m,
            ):
                self.curr_task_type = taskType.global_search
                self.curr_task_id = task_id
                return True
            self._end_assist_session()
            return False

        elif task_str in ("2", "local_approach", "localapproach"):
            if self.local_approacher.start_task(
                task_id=task_id,
                alg_type=alg_type,
                detector_url=detector_url,
                target_labels=target_labels,
                confidence=confidence,
                expect_distance_m=expect_distance_m,
            ):
                self.curr_task_type = taskType.local_approach
                self.curr_task_id = task_id
                return True
            self._end_assist_session()
            return False
        else:
            logging.error(f"任务类型错误：{task_type}")
            self._end_assist_session()
            return False

    def get_task_status(self):
        """
        获取当前任务的状态信息
        
        Returns:
            dict: 包含任务ID、类型、状态、开始时间、结束时间的字典
        """
        if self.local_approacher.is_task_running():
            return self.local_approacher.get_task_status()
        elif self.global_searcher.is_task_running():
            return self.global_searcher.get_task_status()
        elif self.curr_task_type == taskType.local_approach:
            return self.local_approacher.get_task_status()
        elif self.curr_task_type == taskType.global_search:
            local_status = self.local_approacher.get_task_status()
            if local_status and local_status.get("task_id") == self.curr_task_id:
                return local_status
            return self.global_searcher.get_task_status()
        else:
            # 无任务运行时的默认状态
            return {
                "task_id": None,           # 任务ID为空
                "task_type": None,          # 任务类型为空
                "status": taskStatus.waiting,  # 状态为等待中
                "start_time": "",            # 开始时间为空
                "stop_time": "",             # 结束时间为空
            }

    def suspend_current_task(self):
        """
        暂停当前正在执行的任务
        
        Returns:
            dict: 暂停后的任务状态信息
        """
        if self.local_approacher.is_task_running():
            self.local_approacher.suspend_task()
            return self.local_approacher.get_task_status()
        elif self.global_searcher.is_task_running():
            self.global_searcher.suspend_task()
            return self.global_searcher.get_task_status()
        elif self.curr_task_type == taskType.local_approach:
            self.local_approacher.suspend_task()
            return self.local_approacher.get_task_status()
        elif self.curr_task_type == taskType.global_search:
            self.global_searcher.suspend_task()
            return self.global_searcher.get_task_status()
        else:
            return {
                "task_id": None,
                "task_type": None,
                "status": taskStatus.waiting,
                "start_time": "",
                "stop_time": "",
            }