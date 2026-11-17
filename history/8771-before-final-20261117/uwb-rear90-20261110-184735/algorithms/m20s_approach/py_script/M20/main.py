"""
机器人的应用场景描述如下：

数字孪生系统在场馆内的视频中基于AI分析发现有违规事件发生，发送指令给机器人，使其行走到目标点附近。机器人到达后，数字孪生系统发送一条指令给机器人上的服务（HTTP），该服务进一步通过机器人自带的CV视觉、深度相机信息，控制机器人机动行走到距离目标点3米左右。具体过程如下：

1、场馆环境的视频监控经AI分析后发现事件点，通过空间融合算法解算出事件点的坐标，数字孪生系统根据机器人的当前位置和目标位置，规划出路径，发送给机器人，机器人按照此路径自动行走到目标点附近。

2、机器人到达后，数字孪生系统发送一条指令给机器人上的控制服务（HTTP），使机器人自动靠近目标到3米范围左右，执行具体的处理任务。

3、机器人本体上安装了三台RGB摄像头和一台RGBD深度相机：
3.1 RGB相机分别安装在前、左、右三个方位（三个相机的编号分别为cam_f、cam_l、cam_r），RGB相机的取流方式为RTSP，RGB摄像头在机器人本体上的安装朝向也可以通过测量或标定得到，相机的FOV角可以通过相机规格书查到或者通过标定得到。
3.2 深度相机安装在正前方，深度相机通过rostopic发布RGB和深度图像数据，RGBD深度相机的安装朝向通过测量或标定得到，深度相机的内参可以通过ros service得到。

4、机器人本体上还安装了一个AI盒子，部署了2个AI服务：
4.1 AI服务1，作用是，从RTSP视频流中抽取一张图像，检测图像中的违规事件，可以通过HTTP访问，发送时间戳、相机id像到该AI服务中，服务从对应相机中抽取一张图像，执行yolo检测后返回图像中的违规事件的BBOX，BBOX的表达方式为[x1,y1,x2,y2]，如果图像中没有违规事件，返回NULL。
4.2 AI服务2，作用是检测图像中的违规事件，可以通过HTTP访问，发送一张RGB图像到该AI服务中，能够返回图像中的违规事件的BBOX，BBOX的表达方式为[x1,y1,x2,y2]，如果图像中没有违规事件，返回NULL。

5、如果有违规事件，就首先控制机器人的机头对准事件点，然后控制机器人向前行走到距离目标事件点3米处停下，机器人再执行具体的处理任务。

6、机器人的控制服务的主要功能和流程如下：

6.1 从深度相机发布的ros topic中获取一组RGBD数据。

6.2 将RGBD数据中的RGB图像发给AI服务2，如果未检测到目标，就跳转到6.6步；如果检测到了目标，获得了目标的BBOX，就执行6.3步。

6.3 以BBOX的中心点为目标点，利用深度图和相机的内参，计算出目标在深度相机坐标系下的XYZ坐标，同时计算出目标在深度相机坐标系下的方位角。

6.4 将机器人需要旋转的角度、需要前进或后退的距离发给机器人的ros action，使机器人执行旋转、前进或后退动作，使机器人与目标点的距离保持为3米且机头正对目标。

6.5 当目标距离小于3米且机头正对目标后，向数字孪生系统发送状态信息，结束任务。

6.6 请求AI服务1，分别判断三个RGB相机中是否有目标存在。

6.7 如果目标存在，就根据BBOX所在的图像的相机的安装方位角，以及获得的BBOX的数据，计算出机器人需要旋转的角度。

6.8 将机器人需要旋转的角度发给机器人的ros action，使机器人执行转向动作，使机器人机头对准目标事件点。

6.9 休眠1秒，跳转到6.1步。



编写代码，用python：
1、用yolo实现第4条中的两个AI服务，如果yolo检测到目标，则返回第一个框，如果没有检测到，就返回NONE。尽量做到代码复用。用flask封装api接口，请求的字段包括请求时间戳、task_id，返回的字段包括请求时间戳、返回时间戳、task_id、bbox。这里要注意，从rtsp中取帧，不能每次响应都重新初始化解码器，这个过程太消耗资源且响应太慢。
2、编写第6步的服务，需要考虑以下问题：6.1至6.9的功能是否需要拆分开，用多个线程或者多个服务来实现，每个线程或服务分别实现哪些功能？
"""


import os
import sys
import json
import base64
import argparse
from datetime import datetime

import flask
import cv2
import numpy as np

from base_path import data_dir, cfg_dir
from common import logging, read_yaml, write_yaml
from ctrl_logic import ControlService
from task_status import get_status_meta



def get_args():
    """
    解析命令行参数并返回解析后的参数对象
    
    功能说明：
    - 支持定义多个自定义参数（示例包含：文件路径、模式选择、调试开关、可选数值）
    - 提供友好的帮助信息（-h/--help）
    - 处理参数合法性校验
    - 兼容无参数运行场景
    
    返回值：
        argparse.Namespace: 包含所有解析后的参数，可通过 .属性名 访问
    """
    # 创建参数解析器对象，添加程序描述
    parser = argparse.ArgumentParser(
        description="机器人导引控制服务参数",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
        epilog="使用示例： python3 main.py"
    )

    # 解析参数（处理无参数时的异常）
    try:
        args = parser.parse_args()
    except argparse.ArgumentError as err:
        print(f"参数解析错误：{err}", file=sys.stderr)
        parser.print_help(file=sys.stderr)
        sys.exit(1)
    except SystemExit:
        # 处理 -h/--help 时的正常退出
        sys.exit(0)

    return args
args = get_args()


cfg_file = os.path.join(cfg_dir, "M20.yaml")

logging.info("被控机器人型号：M20S (双板智能架构)")
config = read_yaml(cfg_file)
control_service = ControlService(config)

app = flask.Flask(__name__)

# 注册现场可视化调试控制台与诊断路由
from debug_web import register_debug_routes
register_debug_routes(app, control_service, config)

@app.after_request
def add_cors_headers(response):
    response.headers["Access-Control-Allow-Origin"] = "*"
    response.headers["Access-Control-Allow-Headers"] = "Content-Type,Authorization"
    response.headers["Access-Control-Allow-Methods"] = "GET,POST,OPTIONS"
    return response

def serialize_status(data):
    if isinstance(data, dict):
        return {k: serialize_status(v) for k, v in data.items()}
    elif isinstance(data, (list, tuple)):
        return [serialize_status(v) for v in data]
    elif hasattr(data, "value"):
        return data.value
    return data

@app.route('/health', methods=['GET'])
@app.route('/healthz', methods=['GET'])
def health_check():
    """健康检查接口"""
    return flask.jsonify({
        "status": "ok",
        "service": "m20s_approach",
        "port": config.get("local_service_port", 35003),
        "robot_host": config.get("robot_host"),
        "task_running": control_service.is_task_running()
    }), 200

@app.route('/start', methods=['GET', 'POST'])
@app.route('/tasks/start', methods=['GET', 'POST'])
def start_task():
    """启动搜寻和逼近任务"""
    logging.info("\n" + "*" * 100)
    logging.info("启动搜寻逼近任务：收到启动请求...")
    global control_service
    if control_service.is_task_running():
        task_status = serialize_status(control_service.get_task_status())
        logging.error(f"启动搜寻逼近任务：已有任务正在运行，{task_status}")
        return flask.jsonify({
            "code": 901,
            "status": "error", 
            "message": "已有任务正在运行，请先停止当前任务", 
            "data": task_status
        }), 200
    else:
        if flask.request.method == 'GET':
            data = dict(flask.request.args)
        elif flask.request.method == 'POST':
            data = flask.request.get_json(silent=True) or {}
        else:
            return flask.jsonify({"code": 901, "status": "error", "message": "请求方法错误"}), 200

        task_type = data.get("task_type") or control_service.task_type.local_approach
        task_id = data.get("task_id") or f"task_{int(datetime.now().timestamp())}"
        alg_type = data.get("alg_type") or data.get("algorithm_type") or "person"
        detector_url = data.get("detector_url") or data.get("service_url")
        target_labels = data.get("target_labels") or data.get("labels")
        confidence = data.get("confidence") or data.get("threshold")
        expect_distance_m = data.get("expect_distance_m") or data.get("target_distance")

        success = control_service.start_task(
            task_type=task_type,
            task_id=task_id,
            alg_type=alg_type,
            detector_url=detector_url,
            target_labels=target_labels,
            confidence=confidence,
            expect_distance_m=expect_distance_m,
        )
        task_status = serialize_status(control_service.get_task_status())
        if success:
            logging.info(f"启动搜寻逼近任务成功: task_status={task_status}")
            return flask.jsonify({
                "code": 888,
                "status": "success", 
                "message": "搜寻逼近任务已启动", 
                "data": task_status
            }), 200
        else:
            return flask.jsonify({
                "code": 901,
                "status": "error",
                "message": "启动任务失败",
                "data": task_status
            }), 200




@app.route('/stop', methods=['GET', 'POST'])
@app.route('/tasks/stop', methods=['GET', 'POST'])
def suspend_current_task():
    """中止当前任务"""
    logging.info("\n" + "*" * 100)
    logging.info("中止当前任务：收到中止请求...")
    global control_service
    if not control_service.is_task_running():
        return flask.jsonify({
            "code": 901,
            "status": "error", 
            "message": "当前没有运行中的任务"
        }), 200
    else:
        task_status = serialize_status(control_service.suspend_current_task())
        logging.info(f"任务已中止：{task_status}")
        return flask.jsonify({
            "code": 888,
            "status": "success", 
            "message": "任务已中止", 
            "data": task_status
        }), 200

@app.route('/status', methods=['GET'])
@app.route('/tasks/status', methods=['GET'])
def get_status():
    """查询当前状态"""
    global control_service
    task_status = serialize_status(control_service.get_task_status())
    if isinstance(task_status, dict):
        st_code = str(task_status.get("status", "0"))
        meta = get_status_meta(st_code)
        task_status["status_desc"] = meta["desc"] or meta["label"]
        task_status["status_label"] = meta["label"]
        task_status["status_color"] = meta["color"]
        task_status["is_running"] = control_service.is_task_running()
    logging.debug(f"查询当前状态：{task_status}")
    return flask.jsonify({
        "code": 888,
        "status": "success", 
        "message": "", 
        "data": task_status
    }), 200




@app.route('/test_get_rgb_cams_info', methods=['GET'])
def test_get_rgb_cams_info():
    """测试获取所有RGB相机信息"""
    global control_service
    logging.info("\n")
    logging.info("*"*100)
    logging.info("测试获取所有RGB相机信息：收到请求，立即处理")
    control_service.rgb_detector.get_channels()
    # print(control_service.rgb_detector.cams_info)
    logging.info("测试获取所有RGB相机信息：相机信息如下：{}".format(json.dumps(control_service.rgb_detector.cams_info)))
    logging.info("*"*100)
    logging.info("\n")
    # 200 OK：请求成功（转向测试完成）
    return flask.jsonify({
        "code": 888,
        "status": "success", 
        "message": "测试获取所有RGB相机信息：测试完成", 
        "data": control_service.rgb_detector.cams_info}), 200




@app.route('/test_get_rgbd_cam_info', methods=['GET'])
def test_get_rgbd_cam_info():
    """测试获取RGBD相机信息"""
    global control_service
    logging.info("\n")
    logging.info("*"*100)
    logging.info("测试获取RGBD相机信息：收到请求，立即处理")
    data = {}
    data["rgb-shape"] = None
    data["depth-shape"] = None
    data["depth_cam_params"] = None
    _data = control_service.rgbd_detector.get_rgbd_and_caminfo()
    if _data:
        rgb, depth, depth_cam_params = _data
        data["rgb-shape"] = rgb.shape
        data["depth-shape"] = depth.shape
        data["depth-min"] = float(np.min(depth))
        data["depth-max"] = float(np.max(depth))
        data["depth_cam_params"] = {}
        if isinstance(depth_cam_params.D, np.ndarray):
            data["depth_cam_params"]["D"] = depth_cam_params.D.tolist()
        else:
            data["depth_cam_params"]["D"] = depth_cam_params.D
        if isinstance(depth_cam_params.K, np.ndarray):
            data["depth_cam_params"]["K"] = depth_cam_params.K.tolist()
        else:
            data["depth_cam_params"]["K"] = depth_cam_params.K
        if isinstance(depth_cam_params.R, np.ndarray):
            data["depth_cam_params"]["R"] = depth_cam_params.R.tolist()
        else:
            data["depth_cam_params"]["R"] = depth_cam_params.R
        if isinstance(depth_cam_params.P, np.ndarray):
            data["depth_cam_params"]["P"] = depth_cam_params.P.tolist()
        else:
            data["depth_cam_params"]["P"] = depth_cam_params.P
        filename = datetime.now().strftime("%Y%m%d-%H%M%S")
        save_dir = os.path.join(data_dir, "test_save_rgbd")
        os.makedirs(save_dir, exist_ok=True)
        cv2.imwrite(
            os.path.join(save_dir, "{}.jpg".format(filename)),
            cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR),
        )
        write_yaml(
            os.path.join(save_dir, "{}.yaml".format(filename)),
            data
        )
        logging.info("测试获取RGBD相机信息：图像信息如下：{}".format(json.dumps(data)))
        logging.info("*"*100)
        logging.info("\n")
        # 200 OK：请求成功（转向测试完成）
        return flask.jsonify({
            "code": 888,
            "status": "success", 
            "message": "测试获取RGBD相机信息成功", 
            "data": data}), 200
    else:
        logging.error("测试RTSP的AI接口：检测RTSP视频流中的目标失败")
        logging.info("*"*100)
        logging.info("\n")
        return flask.jsonify({
            "code": 901,
            "status": "failed", 
            "message": "测试获取RGBD相机信息失败"
        }), 200




@app.route('/test_ai_rtsp', methods=['GET'])
def test_ai_rtsp():
    """测试RTSP的AI接口"""
    global control_service
    logging.info("\n")
    logging.info("*"*100)
    logging.info("测试RTSP的AI接口：收到请求，立即处理")
    control_service.rgb_detector.get_channels()
    flag_1, flag_2, ret_data_1 = control_service.rgb_detector.detect_target_with_ai_trig_det()
    if flag_1:
        if flag_2:
            cam_position, (img_width, img_height), object_box = ret_data_1
            data = {}
            data["cam_position"] = cam_position
            data["img_width"] = img_width
            data["img_height"] = img_height
            data["object_box"] = object_box
            logging.info("测试RTSP的AI接口：测试成功，结果如下：{}".format(json.dumps(data)))
            logging.info("*"*100)
            logging.info("\n")
            return flask.jsonify({"status": "success", "message": "测试RTSP的AI接口：测试成功", "data": data}), 200
        else:
            logging.info("测试RTSP的AI接口：测试成功，没有检测到目标")
            logging.info("*"*100)
            logging.info("\n")
            return flask.jsonify({"status": "success", "message": "测试RTSP的AI接口：测试成功，没有检测到目标", "data": ret_data_1}), 200
    else:
        logging.error("测试RTSP的AI接口：接口出错")
        logging.info("*"*100)
        logging.info("\n")
        return flask.jsonify({"status": "failed", "message": "测试RGBD的AI接口：接口出错", "data": ret_data_1}), 200




@app.route('/test_ai_rgbd', methods=['GET'])
def test_ai_rgbd():
    """测试RGBD的AI接口"""
    global control_service
    logging.info("\n")
    logging.info("*"*100)
    logging.info("测试RGBD的AI接口：收到请求，立即处理")
    flag_1, ret_data_1 = control_service.rgbd_detector.get_rgbd_and_intrinsics()
    if flag_1:
        rgb, depth, depth_cam_params = ret_data_1
    else:
        logging.error("测试RGBD的AI接口：获取RGBD图像和内参失败")
        logging.info("*"*100)
        logging.info("\n")
        return flask.jsonify({"status": "failed", "message": "测试RGBD的AI接口：获取RGBD图像和内参失败", "data":ret_data_1}), 200
    flag_21, flag_22, ret_data_2 = control_service.rgbd_detector.detect_target_with_ai_img_det(rgb)
    if flag_21:
        if flag_22:
            object_box = ret_data_2
            data = {}
            data["object_box"] = object_box
            data["rgb"] = base64.b64encode(rgb.tobytes()).decode("utf-8")
            logging.info("测试RGBD的AI接口：测试成功，结果如下：{}".format(json.dumps(data)))
            logging.info("*"*100)
            logging.info("\n")
            return flask.jsonify({"status": "success", "message": "测试RGBD的AI接口：测试成功", "data": data}), 200
        else:
            logging.error("测试RGBD的AI接口：没有检测到目标")
            logging.info("*"*100)
            logging.info("\n")
            return flask.jsonify({"status": "failed", "message": "测试RGBD的AI接口：没有检测到目标", "data": ret_data_2}), 200
    else:
        logging.error("测试RGBD的AI接口：接口出错")
        logging.info("*"*100)
        logging.info("\n")
        return flask.jsonify({"status": "failed", "message": "测试RGBD的AI接口：接口出错", "data": ret_data_2}), 200




@app.route('/test_turn', methods=['GET'])
def test_turn():
    """测试机器人转向功能"""
    global control_service
    logging.info("\n")
    logging.info("*"*100)
    logging.info("测试转向：收到转向请求，立即处理")
    # logging.info("测试转向：机器人当前姿态：")
    # curr_data = control_service.robot_controller._request_status()
    # if curr_data:
    #     curr_pos_x, curr_pos_y, curr_pos_z, curr_yaw = curr_data
    # else:
    #     logging.info("测试转向：获取机器人当前姿态失败")
    #     return flask.jsonify({
    #         "status": "error", 
    #         "message": "测试转向：执行失败，获取机器人当前姿态失败"
    #     }), 400
    # logging.info("执行转向……")
    # 获取参数（默认值30，自动转为数值类型）
    try:
        angle_degree = float(flask.request.args.get('angle_degree', 30))
    except ValueError:
        # 400 Bad Request：请求参数无效（角度不是合法数值）
        logging.error("测试转向：参数错误，angle_degree 必须是数值类型")
        logging.info("*"*100)
        logging.info("\n")
        return flask.jsonify({
            "status": "error", 
            "message": "测试转向：参数错误，angle_degree 必须是合法数值（如 90、-45.5）"
        }), 400
    # try:
    if True:
        control_service.robot_controller.turn_a_angle_rad(np.radians(angle_degree), angle_degree)
        logging.info("转向完成")
        logging.info("\n")
        # logging.info("测试转向：机器人当前姿态：")
        # curr_data = control_service.robot_controller._request_status()
        # logging.info(curr_data)
        # logging.info("*"*100)
        # logging.info("\n")
        # 200 OK：请求成功（转向测试完成）
        return flask.jsonify({"status": "success", "message": "测试转向：测试完成"}), 200
    # except Exception as e:
    #     # 500 Internal Server Error：服务器内部错误（转向执行失败）
    #     logging.error(f"测试转向：执行失败，错误信息：{str(e)}")
    #     logging.info("*"*100)
    #     logging.info("\n")
    #     return flask.jsonify({
    #         "status": "error", 
    #         "message": f"测试转向：执行失败，错误信息：{str(e)}"
    #     }), 500




@app.route('/test_move', methods=['GET'])
def test_move():
    """测试机器人平移功能"""
    global control_service
    logging.info("\n")
    logging.info("*"*100)
    logging.info("测试平移：收到请求，立即处理")
    # logging.info("测试平移：机器人当前姿态：")
    # curr_data = control_service.robot_controller._request_status()
    # if curr_data:
    #     curr_pos_x, curr_pos_y, curr_pos_z, curr_yaw = curr_data
    # else:
    #     logging.info("测试平移：获取机器人当前姿态失败")
    #     return flask.jsonify({
    #         "status": "error", 
    #         "message": "测试平移：执行失败，获取机器人当前姿态失败"
    #     }), 400
    # logging.info("执行平移……")
    # 获取当前位置参数
    try:
        vector_x = float(flask.request.args.get('vector_x', 0.3))
        vector_y = float(flask.request.args.get('vector_y', 0))
        vector_z = float(flask.request.args.get('vector_z', 0))
    except ValueError:
        # 400 Bad Request：请求参数无效（平移向量不是合法数值）
        logging.error("测试平移：参数错误，vector_x/y/z 必须是数值类型")
        return flask.jsonify({
            "status": "error", 
            "message": "测试平移：参数错误，vector_x/y/z 必须是合法数值（如 0.5、-1.2）"
        }), 400

    # try:
    if True:
        control_service.robot_controller.move_a_vector_m((
            vector_x, 
            vector_y, 
            vector_z
        ))
        logging.info("平移完成")
        logging.info("\n")
        # logging.info("测试平移：机器人当前姿态：")
        # logging.info(control_service.robot_controller._request_status())
        # logging.info("*"*100)
        # logging.info("\n")
        # 200 OK：请求成功（平移测试完成）
        return flask.jsonify({"status": "success", "message": "测试平移：平移完成"}), 200
    # except Exception as err:
    #     # 500 Internal Server Error：服务器内部错误（平移执行失败）
    #     logging.error(f"测试平移：执行失败，错误信息：{str(err)}")
    #     logging.info("*"*100)
    #     logging.info("\n")
    #     return flask.jsonify({
    #         "status": "error", 
    #         "message": f"测试平移：执行失败，错误信息：{str(err)}"
    #     }), 500




@app.route('/test_cancel', methods=['GET'])
def test_cancel():
    """测试机器人取消导航任务功能"""
    global control_service
    logging.info("\n")
    logging.info("*"*100)
    logging.info("测试取消导航任务：收到请求，立即处理")
    # try:
    if True:
        control_service.robot_controller.cancel_nav_task()
        logging.info("成功取消导航任务")
        logging.info("\n")
        return flask.jsonify({"status": "success", "message": "测试取消导航任务：执行完成"}), 200
    # except Exception as err:
    #     # 500 Internal Server Error：服务器内部错误（取消导航任务执行失败）
    #     logging.error(f"测试取消导航任务：执行失败，错误信息：{str(err)}")
    #     logging.info("*"*100)
    #     logging.info("\n")
    #     return flask.jsonify({
    #         "status": "error", 
    #         "message": f"取消导航任务：执行失败，错误信息：{str(err)}"
    #     }), 500




if __name__ == '__main__':
    # 自动启动 18095 MJPEG 推流兼容服务（支持 /stream/color.mjpg, /snapshot 等）
    try:
        from ros2_mjpeg_streamer import start_streamer_background
        start_streamer_background(port=18095)
    except Exception as e:
        logging.warning(f"启动 18095 端口 MJPEG 推流桥接服务失败: {e}")

    # 启动Flask服务（多线程处理：实时 MJPEG 推流与状态轮询互不阻塞）
    app.run(host='0.0.0.0', port=config["local_service_port"], threaded=True, use_reloader=False)



