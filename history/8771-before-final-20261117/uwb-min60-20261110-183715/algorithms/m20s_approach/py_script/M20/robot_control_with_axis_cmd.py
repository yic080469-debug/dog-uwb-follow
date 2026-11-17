import re
import time
import base64
import struct
import socket
import json
import random
import threading
from typing import Union, List, Tuple, Set, Optional

import numpy as np

from base_path import *
from common import logging, read_yaml
from runtime_state import RUNTIME_STATE


class robotControl(object):
    """
    山猫 M20S 机器狗底盘运动控制驱动 (依据《软件开发指南 V1.0.3》规范实现)
    - 协议: ASDU over TCP/UDP，默认端口 30003 (明文 APDU 通道)
    - 数据编码: JSON 格式 (ASDU=0x01)
    - 心跳: 0x00100064, 0x00000005 (后台守护线程持续发送 >=1Hz)
    - 模式切换: 0x00100002, 0x00500002 (Mode: 0 常规模式, 1 导航模式, 2 辅助模式)
    - 步态切换: 0x00100001, 0x00300002 (GaitParam: 0x1001 基础步态, 0x3002 平地导航步态)
    - 运动状态: 0x00100001, 0x00200002 (MotionParam: 1 站立, 4 趴下, 17 RL控制)
    - 轴指令运控: 0x00100001, 0x00100002 (Items: X, Y, Z, Roll, Pitch, Yaw 范围 [-1.0, 1.0])
    """

    # 官方协议常量定义
    TYPE_MOTION_CTRL = 0x00100001     # 运动控制与状态转换 Type
    CMD_AXIS_CTRL = 0x00100002        # 轴指令运控 Command
    CMD_MOTION_STATE = 0x00200002     # 运动状态转换 (站立/趴下) Command
    CMD_GAIT_CTRL = 0x00300002        # 运动步态切换 Command

    TYPE_USAGE_MODE = 0x00100002      # 机器人使用模式 Type
    CMD_USAGE_MODE = 0x00500002       # 使用模式切换 Command

    # 使用模式常量 (根据《软件开发指南 V1.0.3》第 8 页)
    MODE_REGULAR = 0                  # 常规模式 (手动遥控)
    MODE_NAV = 1                      # 导航模式 (自主导航)
    MODE_ASSIST = 2                   # 辅助模式 (视线对准、局部逼近微调专属模式)

    TYPE_HEARTBEAT = 0x00100064       # 心跳指令 Type
    CMD_HEARTBEAT = 0x00000005        # 心跳指令 Command

    # 步态参数常量
    GAIT_BASIC_REGULAR = 0x1001       # 基础常规步态
    GAIT_FLAT_NAV = 0x3002            # 平地导航步态

    # 运动状态参数常量
    MOTION_STAND = 1                  # 站立
    MOTION_LIE_DOWN = 4               # 趴下
    MOTION_RL_CONTROL = 17            # RL控制状态

    def __init__(self, config: dict):
        self.config = config
        self.client_socket = None
        self.msg_id = 1
        self._lock = threading.Lock()

        # 实时底盘遥测数据缓存
        self.telemetry = {
            "height": 0.0,
            "motion_state": -1,       # 0:空闲/趴卧, 1:站立中, 4:趴下, 17:RL控制
            "gait": 0,
            "usage_mode": 0,          # 0:常规, 1:导航, 2:辅助 (以 BasicStatus.ControlUsageMode 为准)
            "linear_x": 0.0,
            "linear_y": 0.0,
            "angular_z": 0.0,
            "roll": 0.0,
            "pitch": 0.0,
            "yaw": 0.0,
            "remain_mile": 0.0,
            "is_online": False,
            "last_heartbeat_time": 0.0,
            "last_update_time": 0.0,
            "last_yaw_update_time": 0.0,
        }

        # 守护线程控制
        self._running = True
        self._heartbeat_thread = None
        self._recv_thread = None

        # 运控指令节流，避免每个闭环动作重复下发站立/模式确认造成阻塞
        self._last_stand_attempt = 0.0
        self._stand_confirmed_until = 0.0
        self._last_mode_cmd_ts = 0.0
        self._assist_session_active = False
        self._motion_cancel = threading.Event()

        # 尝试建立初始连接并启动后台心跳维持
        try:
            self._create_client_socket()
            self._start_background_workers()
        except Exception as err:
            logging.warning(f"M20S 控制器初始建链异常: {err}")

    def _create_client_socket(self) -> bool:
        """建立与底盘主控板的 Socket 连接"""
        with self._lock:
            if self.client_socket is not None:
                return True

            mode = self.config.get("robot_ctrl_conn_mode", "tcp").lower()
            host = self.config.get("robot_host", "10.21.33.103")
            port = int(self.config.get("robot_tcp_port" if mode == "tcp" else "robot_udp_port", 30003))

            try:
                logging.info(f"正在创建 M20S 机器人控制 {mode.upper()} 客户端: host={host}, port={port}")
                if mode == "udp":
                    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                    sock.settimeout(5.0)
                    self.client_socket = sock
                else:
                    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    sock.settimeout(4.0)
                    sock.connect((host, port))
                    self.client_socket = sock
                logging.info(f"M20S 机器人控制 {mode.upper()} 客户端连接成功！")
                self.telemetry["is_online"] = True
                return True
            except Exception as err:
                self.client_socket = None
                self.telemetry["is_online"] = False
                logging.error(f"M20S 机器人控制 {mode.upper()} 客户端连接失败: {err}")
                return False

    def _start_background_workers(self):
        """启动心跳守护与遥测接收线程"""
        if self._heartbeat_thread is None or not self._heartbeat_thread.is_alive():
            self._heartbeat_thread = threading.Thread(target=self._heartbeat_loop, name="M20S_Heartbeat", daemon=True)
            self._heartbeat_thread.start()

        if self._recv_thread is None or not self._recv_thread.is_alive():
            self._recv_thread = threading.Thread(target=self._recv_telemetry_loop, name="M20S_TelemetryRecv", daemon=True)
            self._recv_thread.start()

    def _create_header(self, data_length: int, json_format: bool = True) -> bytes:
        """
        创建标准 16 字节 ASDU 头部
        - 0..3: 同步字符 0xeb 0x91 0xeb 0x90
        - 4..5: 数据长度 (小端 uint16)
        - 6..7: 报文ID (小端 uint16)
        - 8: ASDU格式 (0x01=JSON, 0x00=XML)
        - 9: 当前包序号 0x00
        - 10: 协议版本号 固定为 0x01 (官方规范必填)
        - 11..15: 预留 5 字节 0x00
        """
        msg_id = self.msg_id
        self.msg_id = (self.msg_id + 1) % 65535 or 1
        asdu_fmt = 0x01 if json_format else 0x00
        hdr = struct.pack('<BBBBHHBBB5s', 0xeb, 0x91, 0xeb, 0x90, data_length, msg_id, asdu_fmt, 0x00, 0x01, b'\x00'*5)
        return hdr

    def _send_single_command_with_json(self, command_type: int, command_code: int, items: dict = None) -> bool:
        """发送单条 JSON 协议指令"""
        if items is None:
            items = {}
        try:
            if not self._create_client_socket():
                return False

            current_time = time.strftime("%Y-%m-%d %H:%M:%S.000", time.localtime())
            json_cmd = {
                "PatrolDevice": {
                    "Type": command_type,
                    "Command": command_code,
                    "Time": current_time,
                    "Items": items
                }
            }
            json_str = json.dumps(json_cmd, separators=(',', ':'))
            payload = json_str.encode('utf-8')
            header = self._create_header(len(payload), json_format=True)
            packet = header + payload

            with self._lock:
                if self.client_socket is None:
                    return False
                mode = self.config.get("robot_ctrl_conn_mode", "tcp").lower()
                if mode == "udp":
                    self.client_socket.sendto(packet, (self.config["robot_host"], int(self.config.get("robot_udp_port", 30000))))
                else:
                    self.client_socket.sendall(packet)
            return True
        except Exception as err:
            logging.error(f"M20S 发送指令失败 [Type=0x{command_type:08X}, Cmd=0x{command_code:08X}]: {err}")
            with self._lock:
                try:
                    if self.client_socket:
                        self.client_socket.close()
                except Exception:
                    pass
                self.client_socket = None
                self.telemetry["is_online"] = False
            return False

    def _send_single_command_with_xml(self, command_type: int, command_code: int, items: dict = None) -> bool:
        """保留方法：将旧的 XML 调用透明映射至 JSON 标准指令，确保系统全生命周期协议统一"""
        return self._send_single_command_with_json(command_type, command_code, items)

    def _heartbeat_loop(self):
        """后台心跳循环线程，以 1Hz 频率维持底盘使能与状态上报"""
        logging.info("M20S 后台心跳维持线程已启动")
        cycle = 0
        while self._running:
            try:
                if self.client_socket is not None:
                    # 心跳指令: Type: 0x00100064, Command: 0x00000005
                    self._send_single_command_with_json(self.TYPE_HEARTBEAT, self.CMD_HEARTBEAT, {})
                    self.telemetry["last_heartbeat_time"] = time.time()
                    cycle += 1
                    # 仅算法任务会话期间保持辅助模式；遥测已确认时不重复下发
                    if (
                        cycle % 5 == 0
                        and self._assist_session_active
                        and self.telemetry.get("height", 0.0) > 0.25
                        and int(self.telemetry.get("usage_mode", -1)) != self.MODE_ASSIST
                    ):
                        self.switch_usage_mode(self.MODE_ASSIST)
                else:
                    # 尝试重新连接
                    self._create_client_socket()
            except Exception as e:
                logging.debug(f"心跳发送异常: {e}")
            time.sleep(0.8)

    def _recv_telemetry_loop(self):
        """后台接收底盘主动上报遥测数据并解析"""
        logging.info("M20S 底盘遥测接收线程已启动")
        buffer = b""
        while self._running:
            try:
                if self.client_socket is None:
                    time.sleep(1.0)
                    continue

                # 读取数据流
                try:
                    chunk = self.client_socket.recv(4096)
                except (socket.timeout, BlockingIOError):
                    continue
                except Exception:
                    time.sleep(0.5)
                    continue

                if not chunk:
                    time.sleep(0.1)
                    continue

                buffer += chunk

                # 循环解析报文
                while len(buffer) >= 16:
                    if buffer[:4] != b'\xeb\x91\xeb\x90':
                        # 查找下一个同步字符
                        idx = buffer.find(b'\xeb\x91\xeb\x90')
                        if idx != -1:
                            buffer = buffer[idx:]
                        else:
                            buffer = b""
                            break

                    if len(buffer) < 16:
                        break

                    data_len, msg_id, asdu_fmt, pkg_no, ver = struct.unpack('<HHBBB', buffer[4:11])
                    total_len = 16 + data_len
                    if len(buffer) < total_len:
                        break  # 数据尚不完整，等待下次继续接收

                    body_bytes = buffer[16:total_len]
                    buffer = buffer[total_len:]

                    try:
                        obj = json.loads(body_bytes.decode('utf-8', errors='ignore'))
                        self._parse_telemetry_packet(obj)
                    except Exception:
                        pass
            except Exception as e:
                logging.debug(f"遥测接收循环异常: {e}")
                time.sleep(0.5)

    def _parse_telemetry_packet(self, data: dict):
        """解析底盘状态包并更新遥测缓存"""
        if not isinstance(data, dict):
            return
        patrol = data.get("PatrolDevice", {})
        items = patrol.get("Items", {})

        # 运动状态解析 (MotionStatus)
        if "MotionStatus" in items:
            ms = items["MotionStatus"]
            self.telemetry["height"] = float(ms.get("Height", self.telemetry["height"]))
            self.telemetry["motion_state"] = int(ms.get("MotionState", self.telemetry["motion_state"]))
            self.telemetry["gait"] = int(ms.get("Gait", self.telemetry["gait"]))
            self.telemetry["linear_x"] = float(ms.get("LinearX", self.telemetry["linear_x"]))
            self.telemetry["linear_y"] = float(ms.get("LinearY", self.telemetry["linear_y"]))
            self.telemetry["angular_z"] = float(ms.get("AngularZ", self.telemetry["angular_z"]))
            self.telemetry["roll"] = float(ms.get("Roll", self.telemetry["roll"]))
            self.telemetry["pitch"] = float(ms.get("Pitch", self.telemetry["pitch"]))
            self.telemetry["yaw"] = float(ms.get("Yaw", self.telemetry["yaw"]))
            self.telemetry["last_yaw_update_time"] = time.time()
            self.telemetry["remain_mile"] = float(ms.get("RemainMile", self.telemetry["remain_mile"]))
            self.telemetry["last_update_time"] = time.time()
            self.telemetry["is_online"] = True

        # 基础状态解析 (BasicStatus)
        if "BasicStatus" in items:
            bs = items["BasicStatus"]
            if "MotionState" in bs:
                self.telemetry["motion_state"] = int(bs["MotionState"])
            if "Gait" in bs:
                self.telemetry["gait"] = int(bs["Gait"])
            if "ControlUsageMode" in bs:
                self.telemetry["usage_mode"] = int(bs["ControlUsageMode"])
            self.telemetry["last_update_time"] = time.time()

    # ==================== 业务控制接口 ====================

    def switch_usage_mode(self, mode_int: int = 2) -> bool:
        """
        切换机器人使用模式 (0x00100002, 0x00500002)
        :param mode_int: 0=常规模式, 1=导航模式, 2=辅助模式 (默认辅助模式)
        """
        mode_names = {0: "常规模式", 1: "导航模式", 2: "辅助模式"}
        logging.info(f"切换机器人使用模式: {mode_int} ({mode_names.get(mode_int, '未知')})")
        res = self._send_single_command_with_json(self.TYPE_USAGE_MODE, self.CMD_USAGE_MODE, {"Mode": mode_int})
        if res:
            self.telemetry["usage_mode"] = mode_int
        return res

    def ensure_assist_mode(self) -> bool:
        """确保底盘处于辅助模式 (Mode: 2)，仅用于显式手动切换"""
        return self._ensure_assist_mode(force=False)

    def begin_assist_session(self) -> bool:
        """算法任务进入辅助模式会话：开始时切换一次，之后仅在遥测偏离时纠偏"""
        self._assist_session_active = True
        logging.info("算法任务开始：切换底盘为辅助模式 (Mode 2)")
        return self._ensure_assist_mode(force=True)

    def end_assist_session(self) -> bool:
        """算法任务结束：交还常规模式，恢复手柄日常操控"""
        self._assist_session_active = False
        self._last_mode_cmd_ts = 0.0
        logging.info("算法任务结束：恢复底盘常规模式 (Mode 0)")
        return self.switch_usage_mode(self.MODE_REGULAR)

    def is_assist_session_active(self) -> bool:
        return self._assist_session_active

    def _ensure_assist_mode(self, force: bool = False) -> bool:
        interval = float(self.config.get("assist_mode_confirm_interval_sec", 2.5))
        now = time.time()
        if not force:
            if int(self.telemetry.get("usage_mode", -1)) == self.MODE_ASSIST:
                return True
            if now - self._last_mode_cmd_ts < interval:
                return True
        self._last_mode_cmd_ts = now
        return self.switch_usage_mode(self.MODE_ASSIST)

    def _switch_run_model_with_xml(self, mode_int: int) -> bool:
        """兼容旧接口名称"""
        return self.switch_usage_mode(mode_int)

    def switch_gait_mode(self, gait_param: int = 0x1001) -> bool:
        """
        切换机器人步态 (0x00100001, 0x00300002)
        :param gait_param: 0x1001=基础常规步态, 0x3002=平地导航步态
        """
        logging.info(f"切换机器人运动步态: 0x{gait_param:04X}")
        return self._send_single_command_with_json(self.TYPE_MOTION_CTRL, self.CMD_GAIT_CTRL, {"GaitParam": gait_param})

    def _switch_gait_model_with_xml(self, mode_int: int) -> bool:
        """兼容旧接口：旧代码传入 1/12 等，统一映射至标准步态"""
        param = self.GAIT_BASIC_REGULAR
        return self.switch_gait_mode(param)

    def stand(self) -> bool:
        """下发站立指令 (MotionParam: 1)，不改变使用模式"""
        logging.info("下发 M20S 底盘【站立】指令...")
        now = time.time()
        self._last_stand_attempt = now
        self._stand_confirmed_until = max(self._stand_confirmed_until, now + 10.0)
        res = self._send_single_command_with_json(self.TYPE_MOTION_CTRL, self.CMD_MOTION_STATE, {"MotionParam": self.MOTION_STAND})
        return res

    def lie_down(self) -> bool:
        """下发趴下指令 (MotionParam: 4)"""
        logging.info("下发 M20S 底盘【趴下】指令...")
        self._stand_confirmed_until = 0.0
        RUNTIME_STATE.note_event("下发趴下指令", level="action")
        # 先停止运动
        self.stop()
        time.sleep(0.2)
        return self._send_single_command_with_json(self.TYPE_MOTION_CTRL, self.CMD_MOTION_STATE, {"MotionParam": self.MOTION_LIE_DOWN})

    def ensure_stand_and_ready(self, timeout_sec: float = 8.0) -> bool:
        """
        运动前状态检查与自立起保护机制：
        - 遥测明确站立时快速通过，60s 内不再重复检查；
        - 遥测明确趴卧时才站立并等待，且带冷却，避免每个闭环动作阻塞 8s；
        - 遥测滞后时低频补发一次站立指令，不阻塞控制循环。
        """
        auto_stand = self.config.get("auto_stand", True)
        if not auto_stand:
            return True

        now = time.time()
        fresh_sec = float(self.config.get("telemetry_fresh_sec", 3.0))
        cooldown = float(self.config.get("stand_retry_cooldown_sec", 10.0))
        last_update = float(self.telemetry.get("last_update_time", 0.0) or 0.0)
        telemetry_fresh = last_update > 0 and (now - last_update) <= fresh_sec
        current_h = float(self.telemetry.get("height", 0.0))
        current_state = int(self.telemetry.get("motion_state", -1))

        if telemetry_fresh and current_h > 0.25 and current_state in (
            self.MOTION_STAND, self.MOTION_RL_CONTROL
        ):
            self._stand_confirmed_until = now + 60.0
            return True

        clearly_lying = telemetry_fresh and (
            current_h <= 0.25 or current_state in (0, self.MOTION_LIE_DOWN)
        )
        if clearly_lying:
            if now - self._last_stand_attempt < cooldown:
                return True
            self._last_stand_attempt = now
            logging.info(
                f"检测到机器人趴卧 (Height={current_h:.3f}m, State={current_state})，自动触发站立指令..."
            )
            RUNTIME_STATE.note_event("检测到趴卧，自动下发站立指令", level="action")
            if not self.stand():
                logging.warning("触发站立指令下发失败")
                return False

            t0 = time.time()
            while time.time() - t0 < timeout_sec:
                time.sleep(0.25)
                h = float(self.telemetry.get("height", 0.0))
                st = int(self.telemetry.get("motion_state", -1))
                if h > 0.25 and st in (self.MOTION_STAND, self.MOTION_RL_CONTROL):
                    logging.info(f"机器人已成功站立就绪！(Height={h:.3f}m, State={st})")
                    self._stand_confirmed_until = time.time() + 60.0
                    time.sleep(0.3)
                    self.switch_gait_mode(self.GAIT_BASIC_REGULAR)
                    return True

            logging.warning("等待机器人站立超时，继续尝试执行运动")
            self._stand_confirmed_until = time.time() + 10.0
            return False

        if now < self._stand_confirmed_until:
            return True
        if now - self._last_stand_attempt < cooldown:
            return True

        # 遥测缺失/滞后：低频补发站立，但不再阻塞闭环等待
        self._last_stand_attempt = now
        self._stand_confirmed_until = now + 10.0
        logging.warning(
            f"底盘遥测滞后 (Height={current_h:.3f}m, State={current_state}, "
            f"Age={(now - last_update) if last_update else -1:.1f}s)，补发站立指令后继续"
        )
        self.stand()
        return True

    def _motion_control(self, speed_6: Union[list, tuple, np.ndarray]) -> bool:
        """
        运动控制指令 (轴指令 0x00100001, 0x00100002)
        :param speed_6: [X, Y, Z, Roll, Pitch, Yaw]，取值范围归一化至 [-1.0, 1.0] 的比例值
        """
        def clamp(val, low=-1.0, high=1.0):
            return max(min(float(val), high), low)

        items = {
            "X": clamp(speed_6[0]),
            "Y": clamp(speed_6[1]),
            "Z": clamp(speed_6[2]),
            "Roll": clamp(speed_6[3]),
            "Pitch": clamp(speed_6[4]),
            "Yaw": clamp(speed_6[5]),
        }
        return self._send_single_command_with_json(self.TYPE_MOTION_CTRL, self.CMD_AXIS_CTRL, items)

    def turn_a_angle_rad(self, angle_rad: float, angle_deg: float, clamp: bool = True) -> bool:
        """
        在当前机体坐标系下旋转指定角度
        :param angle_rad: 旋转弧度 (逆时针/向左为正，顺时针/向右为负)
        :param angle_deg: 旋转角度
        :param clamp: 是否套用最小/最大转角限幅；盲区扫描等固定角度需传 False
        """
        logging.info("*"*80)
        logging.info(f"执行机器人转向控制: 目标角度 = {angle_deg:.2f}° ({angle_rad:.4f} rad)")

        if not self._create_client_socket():
            logging.warning("底盘 Socket 客户端不可用")
            return False

        # 检查并确保机器人处于站立状态
        if not self.ensure_stand_and_ready():
            logging.warning("底盘未就绪，跳过本次转向动作")
            return False

        # 计算旋转角速度比例 (范围 [-1.0, 1.0])
        max_rad_s = float(self.config.get("rotate_speed_max_rad", 2.2))
        speed_ratio = float(self.config.get("rotate_speed_tatio", 0.5))
        target_rad_s = max_rad_s * speed_ratio

        yaw_ratio = speed_ratio if angle_rad > 0 else -speed_ratio
        yaw_ratio = max(min(yaw_ratio, 1.0), -1.0)

        # 限制旋转角度有效范围
        min_rad = float(self.config.get("rotate_min_angle_rad", 0.1))
        max_rad = float(self.config.get("rotate_max_angle_rad", 1.57))
        if clamp:
            abs_rad = max(min(abs(angle_rad), max_rad), min_rad)
        else:
            abs_rad = abs(angle_rad)
        exec_deg = float(np.degrees(abs_rad)) * (1.0 if angle_rad >= 0 else -1.0)

        yaw_gain = float(self.config.get("rotate_yaw_angle_ratio", 1.0))
        dura_time = abs_rad * yaw_gain / target_rad_s
        sleep_interval = float(self.config.get("rotate_sleep_sec", 0.05))

        # 原地转向，不带前向/侧向速度
        assist_x = float(self.config.get("rotate_assist_x_speed", 0.0))
        assist_y = float(self.config.get("rotate_assist_y_speed", 0.0))
        assist_x = max(min(assist_x, 1.0), -1.0)
        assist_y = max(min(assist_y, 1.0), -1.0)

        logging.info(
            f"开始转向下发: 目标 {angle_deg:+.1f}° → 下发 {exec_deg:+.1f}°, "
            f"YawRatio={yaw_ratio:.2f}, AssistX={assist_x:.2f}, 预计持续={dura_time:.2f}s"
        )
        RUNTIME_STATE.begin_action(
            "turn",
            f"旋转对齐 {exec_deg:+.1f}° (预计 {dura_time:.2f}s)",
            dura_time,
        )
        yaw_before = float(self.telemetry.get("yaw") or 0.0)
        yaw_before_at = float(self.telemetry.get("last_yaw_update_time") or 0.0)
        self._motion_cancel.clear()
        try:
            t0 = time.time()
            while time.time() - t0 < dura_time and not self._motion_cancel.is_set():
                self._motion_control((assist_x, assist_y, 0.0, 0.0, 0.0, yaw_ratio))
                time.sleep(sleep_interval)
        finally:
            # 发送刹车停止
            self._motion_control((0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
            RUNTIME_STATE.end_action("turn")
        self._schedule_turn_measurement(exec_deg, dura_time, yaw_before, yaw_before_at)
        logging.info("转向控制指令执行完成")
        logging.info("*"*80)
        return True

    def _schedule_turn_measurement(
        self,
        commanded_deg: float,
        duration_sec: float,
        yaw_before: float,
        yaw_before_at: float,
    ) -> None:
        """在后台核对转向后 MotionStatus 的航向变化，不改动运动指令。"""
        # 重启/首次连接后尚未收到 MotionStatus 时，基准零点不可信，跳过本次核对
        if yaw_before_at <= 0 or time.time() - yaw_before_at > 2.0:
            logging.info(f"转向实测: 指令 {commanded_deg:+.1f}°，转向开始前无新鲜 Yaw 遥测，跳过本次核对")
            return
        turn_end_at = time.time()

        def run() -> None:
            deadline = turn_end_at + 2.0
            time.sleep(0.3)
            while time.time() < deadline:
                yaw_updated_at = float(self.telemetry.get("last_yaw_update_time") or 0.0)
                if self.telemetry.get("is_online") and yaw_updated_at >= turn_end_at:
                    yaw_after = float(self.telemetry.get("yaw") or 0.0)
                    delta = (yaw_after - yaw_before + np.pi) % (2 * np.pi) - np.pi
                    delta_deg = float(np.degrees(delta))
                    # 反馈 Yaw 的符号可能与指令方向相反，按指令方向展示幅值
                    measured_deg = float(np.copysign(abs(delta_deg), commanded_deg or 1.0))
                    if duration_sec > 0 and abs(delta_deg) >= 0.2:
                        rate = abs(delta_deg) / duration_sec
                        logging.info(
                            f"转向实测: 指令 {commanded_deg:+.1f}° / 实测 {measured_deg:+.1f}° / {rate:.1f}°/s "
                            f"(Yaw {yaw_before:.3f}→{yaw_after:.3f} rad)"
                        )
                    else:
                        logging.warning(
                            f"转向实测: 指令 {commanded_deg:+.1f}° / 实测 {measured_deg:+.1f}°，未检出有效转动 "
                            f"(Yaw {yaw_before:.3f}→{yaw_after:.3f} rad)"
                        )
                    return
                time.sleep(0.05)
            logging.warning(f"转向实测: 指令 {commanded_deg:+.1f}°，2.0s 内未收到新的 Yaw 遥测，未核对实际转角")

        threading.Thread(target=run, name="M20S_TurnMeasurement", daemon=True).start()

    def move_a_vector_m(self, xyz: Union[list, tuple, np.ndarray]) -> bool:
        """
        在当前机体坐标系下位移指定距离向量 (主要支持 X 方向前后移动)
        :param xyz: (x, y, z) 单位米，x>0 为前进，x<0 为后退
        """
        dist_x = float(xyz[0])
        logging.info("*"*80)
        logging.info(f"执行机器人位移控制: X目标距离 = {dist_x:.2f} m")

        if not self._create_client_socket():
            logging.warning("底盘 Socket 客户端不可用")
            return False

        # 检查并确保机器人处于站立状态
        if not self.ensure_stand_and_ready():
            logging.warning("底盘未就绪，跳过本次位移动作")
            return False

        # 计算 X 方向速度比例
        max_x_ms = float(self.config.get("move_speed_max_x_ms", 1.5))
        speed_ratio = float(self.config.get("move_speed_x_ratio", 0.5))
        target_x_ms = max_x_ms * speed_ratio

        x_ratio = speed_ratio if dist_x > 0 else -speed_ratio
        x_ratio = max(min(x_ratio, 1.0), -1.0)

        dist_gain = float(self.config.get("move_x_distance_ratio", 1.0))
        dura_time = abs(dist_x * dist_gain) / target_x_ms
        sleep_interval = float(self.config.get("move_sleep_sec", 0.05))

        logging.info(f"开始移动下发: XRatio={x_ratio:.2f}, 预计持续={dura_time:.2f}s")
        direction = "前进" if dist_x >= 0 else "后退"
        RUNTIME_STATE.begin_action(
            "move",
            f"{direction} {abs(dist_x):.2f}m (预计 {dura_time:.2f}s)",
            dura_time,
        )
        self._motion_cancel.clear()
        try:
            t0 = time.time()
            while time.time() - t0 < dura_time and not self._motion_cancel.is_set():
                self._motion_control((x_ratio, 0.0, 0.0, 0.0, 0.0, 0.0))
                time.sleep(sleep_interval)
        finally:
            # 发送刹车停止
            self._motion_control((0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
            RUNTIME_STATE.end_action("move")
        logging.info("位移控制指令执行完成")
        logging.info("*"*80)
        return True

    def stop(self) -> bool:
        """停止机器人所有轴向运动（同时中断正在执行的转向/位移循环）"""
        logging.info("下发底盘【停止】指令")
        self._motion_cancel.set()
        res = self._motion_control((0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
        RUNTIME_STATE.end_action()
        return res

    def cancel_nav_task(self) -> bool:
        """兼容接口：取消任务即下发停止"""
        return self.stop()

    def rotate_yaw_degree(self, angle_deg: float) -> bool:
        """兼容接口：按角度旋转"""
        angle_rad = float(np.radians(angle_deg))
        return self.turn_a_angle_rad(angle_rad, angle_deg)

    def _request_status(self) -> Tuple[float, float, float, float]:
        """兼容接口：返回底盘位姿 (X, Y, Z, Yaw)"""
        yaw = self.telemetry.get("yaw", 0.0)
        height = self.telemetry.get("height", 0.0)
        return (0.0, 0.0, height, yaw)

    def get_robot_telemetry(self) -> dict:
        """获取最新底盘遥测数据字典"""
        return dict(self.telemetry)

    def close(self):
        """释放资源与断开连接"""
        self._running = False
        with self._lock:
            try:
                if self.client_socket:
                    self.client_socket.close()
            except Exception:
                pass
            self.client_socket = None


if __name__ == "__main__":
    cfg = {
        "robot_host": "10.21.33.103",
        "robot_tcp_port": 30003,
        "robot_ctrl_conn_mode": "tcp",
        "rotate_speed_max_rad": 2.2,
        "rotate_speed_tatio": 0.5,
        "rotate_yaw_angle_ratio": 1.0,
        "rotate_min_angle_rad": 0.1,
        "rotate_max_angle_rad": 1.57,
        "rotate_sleep_sec": 0.05,
        "move_speed_max_x_ms": 1.5,
        "move_speed_x_ratio": 0.5,
        "move_x_distance_ratio": 1.0,
        "move_sleep_sec": 0.05,
        "auto_stand": False
    }
    ctrl = robotControl(cfg)
    time.sleep(1.0)
    print("Telemetry:", ctrl.get_robot_telemetry())
    ctrl.close()
