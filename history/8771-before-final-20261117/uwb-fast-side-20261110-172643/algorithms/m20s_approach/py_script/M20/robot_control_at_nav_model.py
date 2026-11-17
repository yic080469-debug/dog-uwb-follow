import re
import time
import base64
import struct
import socket
import json
from typing import Union, List, Tuple, Set, Optional

import numpy as np
import xml.etree.ElementTree as XMLStruct
import xml.etree.ElementTree as ET

from base_path import *
from common import logging, read_yaml



class robotControl(object):
    # 机器人本体坐标系定义：右手坐标系，前方为X，左侧为Y，向上为Z
    def __init__(self, config:dict):
        self.config = config
        self.client_socket = None
        self.msg_id = 0


    # 定义socket连接
    def _create_client_socket(self, ):
        if not self.client_socket:
            # try:
                logging.info("\n")
                logging.info("*"*100)
                logging.info("创建SOCKET机器人控制客户端：host={}, port={}".format(self.config["robot_host"], self.config["robot_port"]))
                # client_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                # client_socket.connect((self.config["robot_host"], self.config["robot_port"]))
                # client_socket.settimeout(10)

                client_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                client_socket.settimeout(15)


                self.client_socket = client_socket
                logging.info("SOCKET机器人控制客户端创建成功。")
                logging.info("*"*100)
                logging.info("\n")
            # except Exception as err:
            #     self.client_socket = None
            #     logging.info("SOCKET机器人控制客户端创建失败：{}".format(err))
            #     logging.info("*"*100)
            #     logging.info("\n")


    def _create_header(self, data_length, json_format=True):
        """
        创建协议头部
        :param data_length: ASDU数据长度
        :param json_format: 是否为JSON格式
        :return: 头部字节串
        """
        header = bytearray(16)
        # 同步字符
        header[0] = 0xeb
        header[1] = 0x91
        header[2] = 0xeb
        header[3] = 0x90
        # 长度（小端序）
        header[4] = data_length & 0xFF
        header[5] = (data_length >> 8) & 0xFF
        # 报文ID（小端序）
        header[6] = self.msg_id & 0xFF
        header[7] = (self.msg_id >> 8) & 0xFF
        # ASDU格式（JSON=0x01，XML=0x00）
        header[8] = 0x01 if json_format else 0x00
        # 预留7字节填0
        for i in range(9, 16):
            header[i] = 0x00
        return header


    def _create_header(self, data_length, json_format=True):
        """
        :param data_length: ASDU数据长度
        :param json_format: 是否为JSON格式
        :return: 头部字节串
        """
        header = bytearray(16)
        # 1-4字节：同步字符（固定为0xeb, 0x91, 0xeb, 0x90）
        header[0] = 0xeb
        header[1] = 0x91
        header[2] = 0xeb
        header[3] = 0x90
        # 5-6字节：ASDU长度（小端字节序）
        header[4:6] = struct.pack('<H', data_length)  # <H 表示小端无符号短整型
        # 7-8字节：报文ID（小端字节序）
        header[6:8] = struct.pack('<H', self.msg_id)
        self.msg_id = (self.msg_id + 1) % 65536  # 循环自增
        # 9字节：ASDU格式（0x01=JSON，0x00=XML）
        header[8] = 0x01 if json_format else 0x00
        # 10-16字节：预留（固定填0x00）
        header[9:16] = b'\x00' * 7
        return bytes(header)



    def _send_single_command(self, command_type, command_code, items=None):
        """
        发送单条指令到机器人
        :param command_type: 指令类型
        :param command_code: 指令代码
        :param items: 指令参数项
        :return: 是否成功
        """
        self._create_client_socket()
        
        try:
            current_time = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime())
            if items is None:
                items = {}
            command = {
                "PatrolDevice": {
                    "Type": command_type,
                    "Command": command_code,
                    "Time": current_time,
                    "Items": items
                }
            }
            # 转换为JSON字符串
            json_str = json.dumps(command, separators=(',', ':'))
            
            # 创建完整消息
            data_length = len(json_str)
            header = self.create_header(self.message_id, data_length)
            message = header + json_str.encode('utf-8')
            
            # 发送消息
            self.client_socket.sendto(message, (self.robot_ip, self.robot_port))
            
            # 递增报文ID（循环）
            self.message_id = (self.message_id + 1) % 65536
            
            return True
            
        except Exception as e:
            print(f"发送指令失败: {e}")
            return False


    # 清理XML字符串中的非法字符
    def _clean_xml_string(self, xml_str: str) -> str:
        """增强版XML清理 - 针对包含非法前缀/特殊字符的场景"""
        # 1. 移除开头的非法字符（如&d、乱码等），保留XML声明开始的部分
        # 匹配<?xml开头的位置，截取之后的内容
        start_idx = xml_str.find('<?xml')
        if start_idx > 0:
            xml_str = xml_str[start_idx:]
        elif start_idx == -1:
            # 没有XML声明的情况，直接清理开头非法字符
            xml_str = re.sub(r'^[^\w<]+', '', xml_str)
            start_idx = xml_str.find('<PatrolDevice>')
            if start_idx == -1:
                logging.info("清洗后的XML信息失败，没有找到PatrolDevice字段")
                return ""
            else:
                xml_str = xml_str[start_idx:]
        # # 2. 移除BOM头
        # if xml_str.startswith('\ufeff'):
        #     xml_str = xml_str[1:]
        # # 3. 移除控制字符和不可见字符（保留换行和制表符）
        # xml_str = re.sub(r'[\x00-\x08\x0b\x0c\x0e-\x1f\x7f]', '', xml_str)
        # # 4. 转义XML特殊字符（仅在未转义的情况下）
        # # 注意：避免重复转义，先检查是否已转义
        # xml_str = xml_str.replace('&amp;', '&')  # 先还原已转义的&
        # xml_str = xml_str.replace('&', '&amp;')  # 转义未转义的&
        # xml_str = xml_str.replace('<', '&lt;')    # 转义<
        # xml_str = xml_str.replace('>', '&gt;')    # 转义>
        # 找到有效字符
        end_idx = xml_str.find('</PatrolDevice>')
        if end_idx == -1:
            logging.info("清洗后的XML信息失败，PatrolDevice字段不完整")
            return ""
        else:
            end_idx = end_idx + len("</PatrolDevice>")
            xml_str = xml_str[:end_idx]
            logging.info("清洗后的XML信息如下：\n{}".format(xml_str))
            return xml_str


    # 解析XML字符串中的姿态和航向信息
    def _extract_pos_from_xml_string(self, xml_str:str):
        # 解析XML字符串中的姿态和航向信息
        # print(xml_str)
        root = XMLStruct.fromstring(xml_str)
        items_node = root.find("Items")
        # 提取并转换字段
        pos_x = items_node.findtext("PosX")
        if pos_x:
            try:
                pos_x = float(pos_x)
            except:
                logging.info("机器人返回的XML信息中没有有效的PosX数据：{}".format(pos_x))
                return None
        else:
            return None
        pos_y = items_node.findtext("PosY")
        if pos_y:
            try:
                pos_y = float(pos_y)
            except:
                logging.info("机器人返回的XML信息中没有有效的PosY数据：{}".format(pos_y))
                return None
        else:
            return None
        pos_z = items_node.findtext("PosZ")
        if pos_z:
            try:
                pos_z = float(pos_z)
            except:
                logging.info("机器人返回的XML信息中没有有效的PosZ数据：{}".format(pos_z))
                return None
        else:
            return None
        yaw = items_node.findtext("Yaw")
        if yaw:
            try:
                yaw = float(yaw)
            except:
                logging.info("机器人返回的XML信息中没有有效的Yaw数据：{}".format(yaw))
                return None
        else:
            return None
        return pos_x, pos_y, pos_z, yaw


    # 使用模式切换
    def _switch_run_model_with_xml(self, model_int:int):
        """使用模式切换"""
        # try:
        if True:
            logging.info("\n")
            logging.info("*"*100)
            logging.info("使用模式切换:")            
            root = XMLStruct.Element("PatrolDevice")
            XMLStruct.SubElement(root, "Type").text = "1101" #自定义获取类型
            XMLStruct.SubElement(root, "Command").text = "5"
            XMLStruct.SubElement(root, "Time").text = time.strftime("%Y-%m-%d %H:%M:%S",time.localtime())
            items = XMLStruct.SubElement(root, "Items")
            items_data = {
                "Mode": model_int,
            }
            for key, value in items_data.items(): #遍历item_data字典
                XMLStruct.SubElement(items, key).text = str(value)  
            xml_string = XMLStruct.tostring(root,encoding='utf-8')
            xml_string = "<?xml version='1.0' encoding='utf-8'?>\n" + xml_string.decode('utf-8').replace('><','>\n<')
            logging.info(f"向机器人发送使用模式切換指令如下：{xml_string}")
            header = self._create_header(len(xml_string), json_format=False, )
            all_data = header+xml_string.encode('utf-8')
            # self.client_socket.send(all_data)
            self.client_socket.sendto(all_data, (self.config["robot_host"], self.config["robot_port"]))
            logging.info("使用模式切换指令已发送")
            # 接收响应数据
            response = self.client_socket.recv(4096) #关闭通道
            if response:
                # 解码
                response = response.decode('utf-8', errors='ignore')
                logging.info("收到机器人反馈信息如下：{}".format(response))
                logging.info("*"*100)
                logging.info("\n")
                return None
            else:
                logging.warning("没有收到反馈信息")
                logging.info("*"*100)
                logging.info("\n")
                return None
        # except socket.timeout:
        #     logging.error("Socket等待超时")
        #     logging.info("*"*100)
        #     logging.info("\n")
        #     return None
        # except UnicodeDecodeError as err:
        #     logging.error("解码出错：{}".format(err))
        #     logging.info("*"*100)
        #     logging.info("\n")
        #     return None
        # except Exception as err:
        #     logging.error("未知错误：{}".format(err))
        #     logging.info("*"*100)
        #     logging.info("\n")
        #     return None


    # 获取机器人在地图坐标系下的位置信息
    def _request_location_in_map_with_xml(self, ):
        """获取机器人在地图坐标系下的位置信息"""
        # try:
        if True:
            logging.info("\n")
            logging.info("*"*100)
            logging.info("获取机器人在地图坐标系下的位置信息:")            
            root = XMLStruct.Element("PatrolDevice")
            XMLStruct.SubElement(root, "Type").text = "1007" #自定义获取类型
            XMLStruct.SubElement(root, "Command").text = "2"
            XMLStruct.SubElement(root, "Time").text = time.strftime("%Y-%m-%d %H:%M:%S",time.localtime())
            XMLStruct.SubElement(root, "Items")
            xml_string = XMLStruct.tostring(root,encoding='utf-8')
            xml_string = "<?xml version='1.0' encoding='utf-8'?>\n" + xml_string.decode('utf-8').replace('><','>\n<')
            # print(xml_string)
            # header = struct.pack("<BBBBHHBBBBBBBB", *(0xeb, 0x91, 0xeb, 0x90, len(xml_string), self.msg_id, 0x00, *((0x00,)*7)))
            header = self._create_header(len(xml_string), json_format=False, )
            all_data = header+xml_string.encode('utf-8')
            # self.client_socket.send(all_data)
            self.client_socket.sendto(all_data, (self.config["robot_host"], self.config["robot_port"]))
            response = self.client_socket.recv(4096)
            if response:
                response = response.decode('utf-8', errors='ignore')
                logging.info("获取机器人在地图坐标系下的位置信息成功，机器人状态信息如下：{}".format(response))
                res = self._extract_pos_from_xml_string(self._clean_xml_string(response))
                if res:
                    pos_x, pos_y, pos_z, yaw = res
                    logging.info("机器人坐标和航向：pos_x={}, pos_y={}, pos_z={}, yaw={}".format(pos_x, pos_y, pos_z, yaw))
                    logging.info("*"*100)
                    logging.info("\n")
                    return pos_x, pos_y, pos_z, yaw
                else:
                    logging.error("机器人返回的XML信息中没有有效的Pos数据")
                    return None
            else:
                logging.warning("Socket没有接收到数据")
                logging.info("*"*100)
                logging.info("\n")
                return None
        # except socket.timeout:
        #     logging.error("Socket等待超时")
        #     logging.info("*"*100)
        #     logging.info("\n")
        #     return None
        # except UnicodeDecodeError as err:
        #     logging.error("解码出错：{}".format(err))
        #     logging.info("*"*100)
        #     logging.info("\n")
        #     return None
        # except Exception as err:
        #     logging.error("未知错误：{}".format(err))
        #     logging.info("*"*100)
        #     logging.info("\n")
        #     return None


    # 初始化和重置定位
    def _reset_location_with_xml(self, location_data):
        """初始化和重置定位"""
        # try:
        if True:
            logging.info("\n")
            logging.info("*"*100)
            logging.info("初始化和重置定位：")            
            root = XMLStruct.Element("PatrolDevice")
            XMLStruct.SubElement(root, "Type").text = "2101" #自定义获取类型
            XMLStruct.SubElement(root, "Command").text = "1"
            XMLStruct.SubElement(root, "Time").text = time.strftime("%Y-%m-%d %H:%M:%S",time.localtime())
            items = XMLStruct.SubElement(root, "Items")
            items_data = {
                "PosX": location_data[0],
                "PosY": location_data[1],
                "PosZ": location_data[2],
                "Yaw": location_data[3],
            }
            logging.info("向机器人发送初始化和重置定位指令如下：")
            logging.info(items_data)
            for key, value in items_data.items(): #遍历item_data字典
                XMLStruct.SubElement(items, key).text = str(value)  
            xml_string = XMLStruct.tostring(root,encoding='utf-8')
            xml_string = "<?xml version='1.0' encoding='utf-8'?>\n" + xml_string.decode('utf-8').replace('><','>\n<')
            header = self._create_header(len(xml_string), json_format=False, )
            all_data = header+xml_string.encode('utf-8')
            # self.client_socket.send(all_data)
            self.client_socket.sendto(all_data, (self.config["robot_host"], self.config["robot_port"]))
            logging.info("初始化和重置定位指令已发送")
            # 接收响应数据
            response = self.client_socket.recv(4096) #关闭通道
            if response:
                # 解码
                response = response.decode('utf-8', errors='ignore')
                logging.info("收到机器人反馈信息如下：{}".format(response))
                logging.info("*"*100)
                logging.info("\n")
                return None
            else:
                logging.warning("没有收到反馈信息")
                logging.info("*"*100)
                logging.info("\n")
                return None
        # except socket.timeout:
        #     logging.error("Socket等待超时")
        #     logging.info("*"*100)
        #     logging.info("\n")
        #     return None
        # except UnicodeDecodeError as err:
        #     logging.error("解码出错：{}".format(err))
        #     logging.info("*"*100)
        #     logging.info("\n")
        #     return None
        # except Exception as err:
        #     logging.error("未知错误：{}".format(err))
        #     logging.info("*"*100)
        #     logging.info("\n")
        #     return None


    # 发送导航点xml
    def _send_nav_point(self, pos_x:float, pos_y:float, pos_z:float, angle_yaw_rad:float):
        """发送导航点xml"""
        # try:
        if True:
            logging.info("\n")
            logging.info("*"*100)
            logging.info("即将向机器人发送导航点：")     
            # 准备xml数据
            root = XMLStruct.Element("PatrolDevice")
            XMLStruct.SubElement(root, "Type").text = "1003"
            XMLStruct.SubElement(root, "Command").text = "1"
            XMLStruct.SubElement(root, "Time").text = time.strftime("%Y-%m-%d %H:%M:%S",time.localtime())
            items = XMLStruct.SubElement(root, "Items")
            items_data = {
                "Value": 0,
                "MapID": 0,
                "PosX": pos_x,
                "PosY": pos_y,
                "PosZ": pos_z,
                "AngleYaw": angle_yaw_rad,
                "PointInfo": 1,
                "Gait": 0x3003, #
                "Speed": 0,
                "Manner": 0,
                "ObsMode": 0,
                "NavMode": 1,
                # "Terrain": "0",
                # "Posture": "0",
            }
            logging.info("向机器人发送导航指令如下：")
            logging.info(items_data)
            for key, value in items_data.items(): #遍历item_data字典
                XMLStruct.SubElement(items, key).text = str(value)  
            xml_string = XMLStruct.tostring(root,encoding='utf-8')
            xml_string = "<?xml version='1.0' encoding='utf-8'?>\n" + xml_string.decode('utf-8').replace('><','>\n<')
            # print(xml_string)
            header = self._create_header(len(xml_string), json_format=False)
            # 数据编码
            all_data = header+xml_string.encode('utf-8')
            # 发送数据
            # self.client_socket.send(all_data)
            self.client_socket.sendto(all_data, (self.config["robot_host"], self.config["robot_port"]))
            logging.info("导航指令已发送")
            # 接收响应数据
            response = self.client_socket.recv(4096) #关闭通道
            if response:
                # 解码
                response = response.decode('utf-8', errors='ignore')
                logging.info("收到机器人反馈信息如下：{}".format(response))
                logging.info("*"*100)
                logging.info("\n")
                return None
            else:
                logging.warning("没有收到反馈信息")
                logging.info("*"*100)
                logging.info("\n")
                return None
        # except socket.timeout:
        #     logging.error("Socket超时")
        #     logging.info("*"*100)
        #     logging.info("\n")
        #     return None
        # except UnicodeDecodeError as err:
        #     logging.error("编码错误".format(err))
        #     logging.info("*"*100)
        #     logging.info("\n")
        #     return None
        # except Exception as err:
        #     logging.error("未知错误：{}".format(err))
        #     logging.info("*"*100)
        #     logging.info("\n")
        #     return None


    # 取消当前导航任务
    def cancel_nav_task(self, ):
        """取消当前导航任务"""
        self._create_client_socket()
        self._switch_run_model_with_xml(1)
        try:
            logging.info("\n")
            logging.info("*"*100)
            logging.info("取消当前导航任务：")     
            # 准备xml数据
            root = XMLStruct.Element("PatrolDevice")
            XMLStruct.SubElement(root, "Type").text = "1004"
            XMLStruct.SubElement(root, "Command").text = "1"
            XMLStruct.SubElement(root, "Time").text = time.strftime("%Y-%m-%d %H:%M:%S",time.localtime())
            XMLStruct.SubElement(root, "Items")
            logging.info("向机器人发送取消导航任务指令如下：")
            xml_string = XMLStruct.tostring(root, encoding='utf-8')
            xml_string = "<?xml version='1.0' encoding='utf-8'?>\n" + xml_string.decode('utf-8').replace('><','>\n<')
            header = self._create_header(len(xml_string), json_format=False)
            # 数据编码
            all_data = header+xml_string.encode('utf-8')
            # 发送数据
            # self.client_socket.send(all_data)
            self.client_socket.sendto(all_data, (self.config["robot_host"], self.config["robot_port"]))
            logging.info("取消导航任务的指令已发送")
            # 接收响应数据
            response = self.client_socket.recv(4096) #关闭通道
            if response:
                # 解码
                response = response.decode('utf-8', errors='ignore')
                logging.info("收到机器人反馈信息如下：{}".format(response))
                logging.info("*"*100)
                logging.info("\n")
                return None
            else:
                logging.warning("没有收到反馈信息")
                logging.info("*"*100)
                logging.info("\n")
                return None
        except socket.timeout:
            logging.error("Socket超时")
            logging.info("*"*100)
            logging.info("\n")
            return None
        except UnicodeDecodeError as err:
            logging.error("编码错误".format(err))
            logging.info("*"*100)
            logging.info("\n")
            return None
        except Exception as err:
            logging.error("未知错误：{}".format(err))
            logging.info("*"*100)
            logging.info("\n")
            return None


    def turn_a_angle_rad(self, angle_rad:float, angle_deg:float):
        # 在机器人当前本体坐标系下，旋转一个角度
        # 注意，这个地方是否是错的，云深处给的接口是否无法实现这个功能
        # 因为，接口1003需要输入的是在地图坐标系下的航向，而此处的angle_rad是本体坐标系下的角度
        self._create_client_socket()
        self.cancel_nav_task()
        logging.info("\n")
        logging.info("*"*100)
        logging.info("执行机器人转向指令，机器人当前本体坐标系下角度（Rad/Deg）：{}/{}".format(angle_rad, angle_deg)) 
        logging.info("*"*100)
        logging.info("\n")
        logging.info("查询转向前的机器人状态：")
        res = self._request_location_in_map_with_xml()
        if res:
            pos_x, pos_y, pos_z, yaw_rad = res
            self._reset_location_with_xml(res)
            self._send_nav_point(pos_x, pos_y, pos_z, yaw_rad+angle_rad)
            logging.info("查询转向后的机器人状态：")
            self._request_location_in_map_with_xml()
        else:
            logging.info("查询转向前的机器人状态失败")
            logging.info("执行机器人转向指令失败")
            logging.info("*"*100)
            logging.info("\n")


    def move_a_vector_m(self, xyz:Union[list, tuple, np.ndarray]):
        # 在机器人当前本体坐标系下，移动一个向量
        self._create_client_socket()
        self.cancel_nav_task()
        logging.info("\n")
        logging.info("*"*100)
        logging.info("执行机器人移动指令：在机器人当前本体坐标系下移动一个向量（m）：{}".format(xyz)) 
        logging.info("*"*100)
        logging.info("\n")
        logging.info("查询移动前的机器人状态：")
        # 机器人的当前位姿
        res = self._request_location_in_map_with_xml()
        if res:
            pos_x, pos_y, pos_z, yaw_rad = res
            # 计算目标点在全局坐标系的中的位姿
            dist = np.linalg.norm(np.array(xyz))
            dx = dist * np.cos(yaw_rad)
            dy = dist * np.sin(yaw_rad)
            # 下发运动指令
            self._reset_location_with_xml(res)
            self._send_nav_point(pos_x+dx, pos_y+dy, pos_z, yaw_rad)
            logging.info("查询移动后的机器人状态：")
            self._request_location_in_map_with_xml()
        else:
            logging.info("查询移动前的机器人状态失败")
            logging.info("执行机器人移动指令失败")
            logging.info("*"*100)
            logging.info("\n")



if __name__=="__main__":
    config = read_yaml("/media/rdl/Data/HSAI_work_2/大运中心机器人和数字孪生/机器人导引/app/config/bobcat.yaml")
    ctrl = robotControl(config)
    ctrl._create_client_socket()
    data1 = ctrl._request_location_in_map_with_xml()
    print(data1)
    if data1:
        pos_x, pos_y, pos_z, yaw = data1
        data2 = ctrl.turn_a_angle_rad(-3.1416/6, -30)
        # data3 = ctrl.move_a_vector_m((2,0,0))
