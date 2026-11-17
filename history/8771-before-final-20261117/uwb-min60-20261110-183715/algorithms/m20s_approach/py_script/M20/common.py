import os
import time
import base64
import socket
import logging
from logging.handlers import RotatingFileHandler
from datetime import datetime
from typing import List

import cv2
import yaml
import numpy as np
import netifaces

from base_path import *

# 容器默认使用 UTC；统一按北京时间显示日志、调试台和协议 Time 字段
if hasattr(time, "tzset"):
    os.environ["TZ"] = "CST-8"
    time.tzset()




def init_logging(level:int=20):
    # 1. 获取根 Logger
    root_logger = logging.getLogger()
    # 2. 清除 rospy 添加的 ROS 处理器（可选：若想完全独立于 ROS 日志）
    root_logger.handlers.clear()
    # 3. 设置日志级别（按需调整：DEBUG/INFO/WARN）
    root_logger.setLevel(level)
    # 4. 添加控制台输出处理器（核心：恢复控制台日志）
    console_handler = logging.StreamHandler()
    # 5. 设置日志格式（可选，美化输出）
    formatter = logging.Formatter(
        # '%(asctime)s - %(name)s - %(levelname)s - %(message)s',
        '%(asctime)s - %(levelname)s - %(message)s'
    )
    console_handler.setFormatter(formatter)
    # 6. 将控制台日志处理器添加到根Logger
    root_logger.addHandler(console_handler)
    # 7. 设置文件日志
    global log_dir
    log_dir = os.path.expanduser(log_dir)
    log_filename = time.strftime("%Y-%m-%d") + ".log"
    log_filepath = os.path.join(log_dir, log_filename)
    if not os.path.exists(log_dir):
        os.makedirs(log_dir)
    file_handler = RotatingFileHandler(
        filename=log_filepath,
        maxBytes=100 * 1024 * 1024,  # 单个文件最大 100MB
        backupCount=30,  # 保留 5 个历史文件
        encoding='utf-8',
        delay=False,
        mode='a'
    )
    # 8. 设置文件日志格式
    file_handler.setFormatter(formatter)
    # 6. 文件日志将处理器添加到根Logger
    root_logger.addHandler(file_handler)


def init_logging(level:int=20):
    """
    优化版日志初始化：解决 ROS 2 冲突 + 避免重复输出 + 保留原有核心功能
    """
    # 1. 获取根 Logger
    root_logger = logging.getLogger()
    
    # 2. 【核心修复1】清空根 Logger 所有已有处理器（解决重复输出的关键）
    # 包括 ROS 2 自动注入的处理器、旧的控制台/文件处理器
    root_logger.handlers.clear()
    
    # 3. 设置日志级别（按需调整：DEBUG=10/INFO=20/WARN=30/ERROR=40）
    root_logger.setLevel(level)
    
    # 4. 添加控制台输出处理器（核心：仅保留一个控制台处理器）
    console_handler = logging.StreamHandler()
    # 5. 设置日志格式（保留你原有美化格式）
    formatter = logging.Formatter(
        '%(asctime)s - %(levelname)s - %(filename)s - %(lineno)d - %(message)s'
    )
    console_handler.setFormatter(formatter)
    # 给控制台处理器设置级别（可选：和根日志级别一致）
    console_handler.setLevel(level)
    root_logger.addHandler(console_handler)
    
    # 6. 设置文件日志（保留你原有 RotatingFileHandler 配置）
    global log_dir
    log_dir = os.path.expanduser(log_dir)
    log_filename = time.strftime("%Y-%m-%d") + ".log"
    log_filepath = os.path.join(log_dir, log_filename)
    
    # 确保日志目录存在
    if not os.path.exists(log_dir):
        os.makedirs(log_dir)
        root_logger.debug(f"日志目录创建成功：{log_dir}")
    
    # 配置文件旋转处理器（保留 100MB 单个文件、30 个备份的配置）
    file_handler = RotatingFileHandler(
        filename=log_filepath,
        maxBytes=100 * 1024 * 1024,  # 单个文件最大 100MB
        backupCount=30,  # 保留 30 个历史文件
        encoding='utf-8',
        delay=False,
        mode='a'
    )
    # 7. 设置文件日志格式（和控制台格式一致）
    file_handler.setFormatter(formatter)
    file_handler.setLevel(level)
    root_logger.addHandler(file_handler)
init_logging(20)



def read_yaml(file_path:str):
    with open(file_path, mode="r", encoding="utf-8",) as fp:
        config = yaml.load(fp, Loader=yaml.SafeLoader, )
        fp.close()
    return config


def write_yaml(file_path:str, data):
    with open(file_path, "w+", encoding="utf-8") as fp:
        yaml.dump(data, fp, indent=4, default_flow_style=False, allow_unicode=True, sort_keys=False)
        fp.close()


def image_file_to_base64_str(
        image_path: str, 
        encode_format: str = 'jpg',
        compression_level:int = 95,
        is_add_head:bool = True,
    ) -> str:
    """
    从本地图像文件读取并编码为 Base64 字符串
    :param image_path: 本地图像文件路径（支持 jpg/png/bmp 等 OpenCV 支持的格式）
    :param encode_format: 编码格式，支持 'jpg' 或 'png'（jpg 体积更小，png 支持透明通道）
    :return: Base64 编码字符串（带数据协议头，如 "data:image/jpeg;base64,xxx"）
    """
    # 1. 读取图像（OpenCV 默认读取为 BGR 格式）
    img = cv2.imread(image_path)
    if img is None:
        raise ValueError(f"无法读取图像文件：{image_path}（请检查路径是否正确或文件是否损坏）")
    
    # 2. 编码为指定格式的字节流
    # 根据编码格式选择对应的 OpenCV 编码标志
    encode_param = [cv2.IMWRITE_JPEG_QUALITY, compression_level] if encode_format.lower() == 'jpg' else [cv2.IMWRITE_PNG_COMPRESSION, compression_level]
    ret, buffer = cv2.imencode(f'.{encode_format}', img, encode_param)
    if not ret:
        raise RuntimeError(f"图像编码为 {encode_format} 失败")
    
    # 3. 字节流转换为 Base64 字符串
    base64_str = base64.b64encode(buffer).decode('utf-8')
    
    # 4. 添加数据协议头（便于前端直接使用，如 <img src="xxx">）
    if is_add_head:
        data_header = f"data:image/{encode_format.lower()};base64,"
        return data_header + base64_str
    else:
        return base64_str


def image_np_to_base64_str(
        img: np.ndarray, 
        encode_format: str = 'jpg', 
        compression_level:int = 95,
        is_add_head:bool = True,
    ) -> str:
    """
    将内存中的 OpenCV 图像（numpy 数组）编码为 Base64 字符串
    :param img: OpenCV 格式的图像（numpy.ndarray，BGR 通道顺序）
    :param encode_format: 编码格式，支持 'jpg' 或 'png'
    :return: Base64 编码字符串（带数据协议头）
    """
    # 检查输入是否为有效的图像数组
    if not isinstance(img, np.ndarray) or len(img.shape) not in (2, 3):
        raise TypeError("输入必须是 OpenCV 格式的 numpy 图像数组（灰度图2维/彩色图3维）")
    
    # 编码为字节流
    encode_param = [cv2.IMWRITE_JPEG_QUALITY, compression_level] if encode_format.lower() == 'jpg' else [cv2.IMWRITE_PNG_COMPRESSION, compression_level]
    ret, buffer = cv2.imencode(f'.{encode_format}', img, encode_param)
    if not ret:
        raise RuntimeError(f"图像编码为 {encode_format} 失败")
    
    # 转换为 Base64
    base64_str = base64.b64encode(buffer).decode('utf-8')
    # 添加协议头
    if is_add_head:
        data_header = f"data:image/{encode_format.lower()};base64,"
        return data_header + base64_str
    else:
        return base64_str

    
def base64_str_to_image_np(base64_str: str):
    """将 Base64 字符串解码为图像"""
    # 去除数据协议头
    base64_data = base64_str.split(',')[-1]
    # Base64 解码为字节流
    img_bytes = base64.b64decode(base64_data)
    # 转换为 numpy 数组
    img_array = np.frombuffer(img_bytes, np.uint8)
    # 解码为 OpenCV 图像
    img = cv2.imdecode(img_array, cv2.IMREAD_COLOR)
    return img


def raw_img_np_to_base64_str(img:np.ndarray):
    raw_binary = img.tobytes()
    return base64.b64encode(raw_binary).decode("utf-8")


def np_img_bgr_to_base64_no_head(img_bgr: np.ndarray, img_frmt: str = '.jpg') -> str:
    """
    将 numpy 图像转换为接口要求的 base64 字符串（去除 data 标识）
    :param img_bgr: numpy 图像矩阵（要求 dtype=uint8，形状为 (h, w, 3) BGR 或 (h, w) 灰度图）
    :param img_format: 图像编码格式（.jpg 或 .png）
    :return: 纯 base64 字符串（无 data:image/xxx;base64, 前缀）
    """
    try:
        # 步骤1：校验 numpy 图像格式（避免编码失败）
        if img_bgr.dtype != np.uint8:
            # 若为 float32 等格式（如深度图），归一化到 0-255 转为 uint8
            img_bgr = (img_bgr * 255).astype(np.uint8)
        
        # 步骤2：OpenCV 编码为图像二进制流（核心步骤，补全图像格式信息）
        # cv2.imencode(格式, 图像) 返回 (是否成功, 二进制流)
        # 注意：OpenCV 默认处理 BGR 格式，若你的 numpy 图像是 RGB，需先转换
        # if len(img_bgr.shape) == 3 and img_bgr.shape[2] == 3:
        #     numpy_img_bgr = cv2.cvtColor(img_bgr, cv2.COLOR_RGB2BGR)  # RGB → BGR 适配 OpenCV
        # else:
        #     numpy_img_bgr = numpy_img
        
        ret, img_buffer = cv2.imencode(img_frmt, img_bgr)
        if not ret:
            raise Exception("OpenCV 图像编码失败")
        
        # 步骤3：二进制流 → base64 编码
        # img_buffer 是 numpy 数组，先转为 bytes，再编码
        img_bytes = img_buffer.tobytes()
        base64_str = base64.b64encode(img_bytes).decode('utf-8')  # 编码后转字符串（避免 b'xxx' 字节串格式）
        
        # 步骤4：确保去除 base64 标识（接口要求）
        # 若编码后意外带有前缀，直接截取后面部分；无前缀则直接返回
        if ',' in base64_str:
            base64_str = base64_str.split(',')[-1]
        
        return base64_str
    
    except Exception as err:
        raise Exception(f"numpy 图像转 base64 失败：{err}")




def raw_base64_str_to_img_np(b64_str:str, shape:tuple)->np.ndarray:
    raw_binary = base64.b64decode(b64_str)
    np_img = np.frombuffer(raw_binary, dtype=np.uint8).reshape(shape)
    return np_img


def get_local_ipv4_addresses() -> List[str]:
    """
    获取本机所有非回路（非127.0.0.1）的IPv4地址列表
    适配ROS1/Docker环境，自动过滤虚拟网卡（如docker0、lo）
    """
    ip_list = []
    # try:
    # 遍历所有网络接口
    for interface in socket.if_nameindex():
        iface_name = interface[1]
        # 过滤虚拟网卡（可根据实际环境调整过滤规则）
        if iface_name in ["lo", "docker0", "veth"] or "virbr" in iface_name:
            continue
        # 获取接口IP地址
        addrs = socket.getaddrinfo(
            iface_name, None, socket.AF_INET, socket.SOCK_DGRAM, 0, socket.AI_PASSIVE
        )
        for addr in addrs:
            ip = addr[4][0]
            if ip != "127.0.0.1" and ip not in ip_list:
                ip_list.append(ip)
    # except Exception as e:
    #     print(f"获取IP地址失败：{str(e)}")
    # return ip_list


def get_local_ipv4_addresses() -> List[str]:
    """
    修复域名解析失败问题：使用netifaces库获取IP
    兼容Windows/Linux/Docker，过滤虚拟网卡和回路地址
    """
    ip_list = []
    try:
        # 获取所有网络接口名称（如eth0、wlan0、enp0s3等）
        interfaces = netifaces.interfaces()
        for iface in interfaces:
            # 过滤虚拟网卡（可根据实际环境调整）
            if iface in ["lo", "docker0", "veth"] or "virbr" in iface or "docker" in iface:
                continue
            
            # 获取接口的IPv4地址信息（AF_INET表示IPv4）
            try:
                addr_info = netifaces.ifaddresses(iface)[netifaces.AF_INET]
            except KeyError:
                continue  # 跳过无IPv4地址的接口（如未连接的网卡）
            
            # 提取IP地址，过滤回路地址（127.0.0.1）
            for addr in addr_info:
                ip = addr.get("addr")
                if ip and ip != "127.0.0.1" and ip not in ip_list:
                    ip_list.append(ip)
    except Exception as e:
        print(f"获取IP地址失败：{str(e)}")
    return ip_list



# ------------------- 示例使用 -------------------
if __name__ == "__main__":
    # img_file = "E:\\work\\实施项目\\大运中心机器人和数字孪生\\机器人导引\\app\\ref\\臻识Demo\\vzbox-alg\\01671.png"
    img_file = "/media/rdl/Data1/HSAI_work_2/大运中心机器人和数字孪生/机器人导引/app/datas/test_images/路边摊-1.jpg"
    print(os.path.exists(img_file))
    img_org = cv2.imread(img_file)
    print(img_org.shape, img_org.size)

    b64_img_str = image_np_to_base64_str(
        img_org, 
        encode_format="png", 
        compression_level=0, 
        is_add_head=False
    )
    print(len(b64_img_str))


    img_np = base64_str_to_image_np(b64_img_str)

    cv2.imshow("test-1", img_np)
    cv2.waitKey()


    raw_b64_img_str, shape = raw_img_np_to_base64_str(img_org)
    print(len(raw_b64_img_str))
    raw_img_np = raw_base64_str_to_img_np(raw_b64_img_str, shape)
    cv2.imshow("test-2", raw_img_np)
    cv2.waitKey()


    print(len("test_image_data_placeholder"))
    test_image = b"test_image_data_placeholder"
    print(len(test_image))
    image_data = base64.b64encode(test_image).decode('utf-8')
    print(len(image_data))

    print(len("*"*3694761))
    test_image = bytes("*"*3694761, encoding="utf-8")
    print(len(test_image))
    image_data = base64.b64encode(test_image).decode('utf-8')
    print(len(image_data))

    ip_list = get_local_ipv4_addresses()
    print(ip_list)