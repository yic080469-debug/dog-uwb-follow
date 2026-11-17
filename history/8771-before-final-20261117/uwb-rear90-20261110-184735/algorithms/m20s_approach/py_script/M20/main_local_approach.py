

import os
import sys
import json
import array
import base64
import argparse
from datetime import datetime

import flask
import cv2
import numpy as np

from base_path import data_dir, cfg_dir
from common import logging, read_yaml, write_yaml
from task_status import taskStatus
from task_status import taskType
from event_detect_in_rgbd import eventMeasureInRgbd
from event_detect_in_rtsp import eventDetectInRgb
from robot_control_with_axis_cmd import robotControl
from local_approach import localApproach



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

logging.info(f"被控机器人型号：M20")
config = read_yaml(cfg_file)
rgbd_detector = eventMeasureInRgbd(config)
rgb_detector = eventDetectInRgb(config)
robot_controller = robotControl(config)
control_service_local = localApproach(
    config,
    robot_controller,
    rgbd_detector,
    rgb_detector,
)

app = flask.Flask(__name__)



@app.route('/start', methods=['GET', 'POST'])
def start_task():
    """启动搜寻和逼近任务"""
    logging.info("\n")
    logging.info("*"*100)
    logging.info("启动搜寻逼近任务：启动任务……")
    global control_service_local
    if control_service_local.is_task_running():
        # Conflict：请求冲突（已有任务运行，无法重复启动）
        task_status = control_service_local.get_task_status()
        logging.error("启动搜寻逼近任务：已有任务正在运行，请先停止当前任务， {}".format(task_status))
        logging.info("*"*100)
        logging.info("\n")
        return flask.jsonify({
            "code": 901,
            "status": "error", 
            "message": "已有任务正在运行，请先停止当前任务", 
            "data":task_status
        }), 200
    else:
        if flask.request.method == 'GET':
            data = dict(flask.request.args)
        elif flask.request.method == 'POST':
            data = flask.request.get_json()
        else:
            logging.error("启动搜寻逼近任务：请求方法错误 {}".format(flask.request.method))
            logging.info("*"*100)
            logging.info("\n")
            return flask.jsonify({
                "code": 901,
                "status": "error", 
                "message": "请求方法错误"
            }), 200
        if "task_type" not in data:
            logging.error("启动搜寻逼近任务：启动搜寻逼近任务，请求参数缺少任务类型，{}".format(data))
            logging.info("*"*100)
            logging.info("\n")
            return flask.jsonify({
                "code": 901,
                "status": "error", 
                "message": "启动搜寻逼近任务，请求参数缺少任务类型"
            }), 200
        if "task_id" not in data:
            logging.error("启动搜寻逼近任务：请求参数缺少任务ID，{}".format(data))
            logging.info("*"*100)
            logging.info("\n")
            return flask.jsonify({
                "code": 901,
                "status": "error", 
                "message": "启动搜寻逼近任务，请求参数缺少任务ID"
            }), 200
        if "alg_type" not in data:
            logging.error("启动搜寻逼近任务：请求参数缺少算法类型，{}".format(data))
            logging.info("*"*100)
            logging.info("\n")
            return flask.jsonify({
                "code": 901,
                "status": "error", 
                "message": "启动搜寻逼近任务，请求参数缺少算法类型"
            }), 200

        task_type = data["task_type"]
        if task_type not in (taskType.global_search.value,  taskType.local_approach.value):
            logging.error("启动搜寻逼近任务：任务类型错误，{}".format(data))
            logging.info("*"*100)
            logging.info("\n")
            return flask.jsonify({
                "code": 901,
                "status": "error", 
                "message": "启动搜寻逼近任务，任务类型错误"
            }), 200
        task_id = data["task_id"]
        if task_id in (None, ""):
            logging.error("启动搜寻逼近任务：任务ID错误，{}".format(data))
            logging.info("*"*100)
            logging.info("\n")
            return flask.jsonify({
                "code": 901,
                "status": "error", 
                "message": "启动搜寻逼近任务，任务ID错误"
            }), 200
        alg_type = data["alg_type"]
        if alg_type in (None, ""):
            logging.error("启动搜寻逼近任务：算法类型错误，{}".format(data))
            logging.info("*"*100)
            logging.info("\n")
            return flask.jsonify({
                "code": 901,
                "status": "error", 
                "message": "启动搜寻逼近任务，算法类型错误"
            }), 200
        flag = control_service_local.start_task(task_id, alg_type, )
        if flag:
            task_status = control_service_local.get_task_status()
            # 200 OK：请求成功（任务正常启动）
            logging.info("启动搜寻逼近任务：任务已启动, task_status={}".format(task_status))
            logging.info("*"*100)
            logging.info("\n")
            return flask.jsonify({
                "code": 888,
                "status": "success", 
                "message": "启动搜寻逼近任务，任务已启动", 
                "data": task_status
            }), 200
        else:
            logging.error("启动搜寻逼近任务：已有任务正在运行，请先停止当前任务， {}".format(control_service_local.get_task_status()))
            logging.info("*"*100)
            logging.info("\n")
            return flask.jsonify({
                "code": 901,
                "status": "error", 
                "message": "已有任务正在运行，请先停止当前任务", 
                "data":None
            }), 200



@app.route('/stop', methods=['GET'])
def suspend_current_task():
    """中止当前任务"""
    logging.info("\n")
    logging.info("*"*100)
    logging.info("中止当前任务：终止任务……")
    global control_service_local
    if not control_service_local.is_task_running():
        # Conflict：请求冲突（无运行中任务，无法终止）
        logging.error("中止当前任务：没有运行中的任务")
        logging.info("*"*100)
        logging.info("\n")
        return flask.jsonify({
            "code": 901,
            "status": "error", 
            "message": "中止当前任务：没有运行中的任务"
        }), 200
    else:
        task_status = control_service_local.suspend_task()
        # 200 OK：请求成功（任务正常终止）
        logging.error("中止当前任务：任务已中止，{}".format(task_status))
        logging.info("*"*100)
        logging.info("\n")
        return flask.jsonify({
            "code": 888,
            "status": "success", 
            "message": "中止当前任务：任务已中止", 
            "data": task_status
        }), 200




@app.route('/status', methods=['GET'])
def get_status():
    """查询当前状态"""
    logging.info("\n")
    logging.info("*"*100)
    logging.info("查询当前状态：")
    global control_service_local
    task_status = control_service_local.get_task_status()
    logging.error("查询当前状态：{}".format(task_status))
    logging.info("\n")
    logging.info("*"*100)
    return flask.jsonify({
        "code": 888,
        "status": "success", 
        "message": "", 
        "data": task_status
    }), 200




@app.route('/test_get_rgb_cams_info', methods=['GET', 'POST'])
def test_get_rgb_cams_info():
    """测试获取所有RGB相机信息"""
    global control_service_local
    logging.info("\n")
    logging.info("*"*100)
    logging.info("测试获取所有RGB相机信息：收到请求，立即处理")
    if flask.request.method == 'GET':
        data = dict(flask.request.args)
    elif flask.request.method == 'POST':
        data = flask.request.get_json()
    alg_type = data.get("alg_type", "unlicensedBusinessVendor")
    logging.info(f"测试获取所有RGB相机信息：算法类型{alg_type}")
    flag = control_service_local.rgb_detector._login()
    if flag:
        cams = control_service_local.rgb_detector._get_cam_channels(alg_type)
        logging.info("测试获取所有RGB相机信息：相机信息如下：{}".format(json.dumps(cams)))
        logging.info("*"*100)
        logging.info("\n")
        # 200 OK：请求成功（转向测试完成）
        return flask.jsonify({
            "code": 888,
            "status": "success", 
            "message": "测试获取所有RGB相机信息：测试完成", 
            "data": cams
        }), 200
    else:
        logging.info("测试获取所有RGB相机信息：获取TOKEN失败")
        logging.info("*"*100)
        logging.info("\n")
        # 200 OK：请求成功（转向测试完成）
        return flask.jsonify({
            "code": 901,
            "status": "failed", 
            "message": "测试获取所有RGB相机信息：获取TOKEN失败", 
            "data": None
        }), 200




@app.route('/test_get_rgbd_cam_info', methods=['GET'])
def test_get_rgbd_cam_info():
    """测试获取RGBD相机信息"""
    global control_service_local
    logging.info("\n")
    logging.info("*"*100)
    logging.info("测试获取RGBD相机信息：收到请求，立即处理")
    data = {}
    data["rgb-shape"] = None
    data["depth-shape"] = None
    data["depth_cam_params"] = None
    _data = control_service_local.rgbd_detector.get_rgbd_and_caminfo()
    if _data:
        bgr, depth, depth_cam_params = _data
        data["rgb-shape"] = bgr.shape
        data["depth-shape"] = depth.shape
        data["depth-min"] = float(np.min(depth))
        data["depth-max"] = float(np.max(depth))
        data["depth_cam_params"] = {}
        print(depth_cam_params)
        print("D", type(data["depth_cam_params"]["D"]))
        print("K", type(data["depth_cam_params"]["K"]))
        print("R", type(data["depth_cam_params"]["R"]))
        print("P", type(data["depth_cam_params"]["P"]))
        if isinstance(depth_cam_params.d, (np.ndarray, )):
            data["depth_cam_params"]["D"] = depth_cam_params.d.tolist()
        elif isinstance(depth_cam_params.d, (array.array, )):
            data["depth_cam_params"]["D"] = list(depth_cam_params.d)
        else:
            data["depth_cam_params"]["D"] = depth_cam_params.d
        print("D", type(data["depth_cam_params"]["D"]))
        if isinstance(depth_cam_params.k, np.ndarray):
            data["depth_cam_params"]["K"] = depth_cam_params.k.tolist()
        elif isinstance(depth_cam_params.k, (array.array, )):
            data["depth_cam_params"]["K"] = list(depth_cam_params.k)
        else:
            data["depth_cam_params"]["K"] = depth_cam_params.k
        print("K", type(data["depth_cam_params"]["K"]))
        if isinstance(depth_cam_params.r, np.ndarray):
            data["depth_cam_params"]["R"] = depth_cam_params.r.tolist()
        elif isinstance(depth_cam_params.r, (array.array, )):
            data["depth_cam_params"]["R"] = list(depth_cam_params.r)
        else:
            data["depth_cam_params"]["R"] = depth_cam_params.r
        print("R", type(data["depth_cam_params"]["R"]))
        if isinstance(depth_cam_params.p, np.ndarray):
            data["depth_cam_params"]["P"] = depth_cam_params.p.tolist()
        elif isinstance(depth_cam_params.p, (array.array, )):
            data["depth_cam_params"]["P"] = list(depth_cam_params.p)
        else:
            data["depth_cam_params"]["P"] = depth_cam_params.p
        print("P", type(data["depth_cam_params"]["P"]))
        filename = datetime.now().strftime("%Y%m%d-%H%M%S")
        save_dir = os.path.join(data_dir, "test_save_rgbd")
        os.makedirs(save_dir, exist_ok=True)
        cv2.imwrite(
            os.path.join(save_dir, "{}.jpg".format(filename)),
            bgr,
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
            "data": data
        }), 200
    else:
        logging.error("测试RTSP的AI接口：检测RTSP视频流中的目标失败")
        logging.info("*"*100)
        logging.info("\n")
        return flask.jsonify({
            "code": 901,
            "status": "failed", 
            "message": "测试获取RGBD相机信息失败"
        }), 200




@app.route('/test_ai_rtsp', methods=['GET', 'POST'])
def test_ai_rtsp():
    """测试RTSP的AI接口"""
    global control_service_local
    logging.info("\n")
    logging.info("*"*100)
    logging.info("测试RTSP的AI接口：收到请求，立即处理")
    if flask.request.method == 'GET':
        data = dict(flask.request.args)
    elif flask.request.method == 'POST':
        data = flask.request.get_json()
    alg_type = data.get("alg_type", "unlicensedBusinessVendor")
    logging.info(f"测试RTSP的AI接口：算法类型{alg_type}")
    ret_data_1 = control_service_local.rgb_detector.detect_target_with_ai_trig_det(alg_type)
    if ret_data_1:
        cam_pos, rect, rectFloat, size_wh = ret_data_1
        data = {}
        data["cam_position"] = cam_pos
        data["img_width"] = size_wh[0]
        data["img_height"] = size_wh[1]
        data["object_box"] = rect
        data["alg_type"] = alg_type
        logging.info("测试RTSP的AI接口：测试成功，结果如下：{}".format(json.dumps(data)))
        logging.info("*"*100)
        logging.info("\n")
        return flask.jsonify({
            "status": "success", 
            "message": "测试RTSP的AI接口：测试成功", 
            "data": data
        }), 200
    else:
        logging.error("测试RTSP的AI接口：接口出错/没有检测到目标")
        logging.info("*"*100)
        logging.info("\n")
        return flask.jsonify({
            "status": "failed", 
            "message": "测试RGBD的AI接口：接口出错/没有检测到目标", 
            "data": ret_data_1
        }), 200




@app.route('/test_ai_rgbd', methods=['GET', 'POST'])
def test_ai_rgbd():
    """测试RGBD的AI接口"""
    global control_service_local
    logging.info("\n")
    logging.info("*"*100)
    logging.info("测试RGBD的AI接口：收到请求，立即处理")
    if flask.request.method == 'GET':
        data = dict(flask.request.args)
    elif flask.request.method == 'POST':
        data = flask.request.get_json()
    alg_type = data.get("alg_type", "unlicensedBusinessVendor")
    logging.info(f"测试RGBD的AI接口：算法类型{alg_type}")
    ret_data_1 = control_service_local.rgbd_detector.get_rgbd_and_caminfo()
    if ret_data_1:
        bgr, depth, caminfo_msg = ret_data_1
    else:
        logging.error("测试RGBD的AI接口：获取RGBD图像和内参失败")
        logging.info("*"*100)
        logging.info("\n")
        return flask.jsonify({
            "status": "failed", 
            "message": "测试RGBD的AI接口：获取RGBD图像和内参失败", 
            "data":ret_data_1
        }), 200
    ret_data_2 = control_service_local.rgb_detector.detect_target_with_ai_img_det(bgr, alg_type)
    if ret_data_2:
        (rect, rectFloat, sz_wh) = ret_data_2
        data = {}
        data["object_box"] = rect
        data["rgb"] = base64.b64encode(bgr.tobytes()).decode("utf-8")
        logging.info("测试RGBD的AI接口：测试成功，结果如下：{}".format(json.dumps(data)))
        logging.info("*"*100)
        logging.info("\n")
        return flask.jsonify({
            "status": "success", 
            "message": "测试RGBD的AI接口：测试成功", 
            "data": data
        }), 200
    else:
        logging.error("测试RGBD的AI接口：接口出错/没有检测到结果")
        logging.info("*"*100)
        logging.info("\n")
        return flask.jsonify({
            "status": "failed", 
            "message": "测试RGBD的AI接口：接口出错/没有检测到结果", 
            "data": ret_data_2
        }), 200




@app.route('/test_turn', methods=['GET', 'POST'])
def test_turn():
    """测试机器人转向功能"""
    global control_service_local
    logging.info("\n")
    logging.info("*"*100)
    logging.info("测试转向：收到转向请求，立即处理")
    # 获取参数（默认值30，自动转为数值类型）
    if flask.request.method == 'GET':
        data = dict(flask.request.args)
    elif flask.request.method == 'POST':
        data = flask.request.get_json()
    angle_degree = data.get("angle_degree", 30)
    logging.info(f"测试转向：转向角度{angle_degree}度")
    # try:
    if True:
        angle_degree = float(angle_degree)
    # except ValueError:
    #     # 400 Bad Request：请求参数无效（角度不是合法数值）
    #     logging.error("测试转向：参数错误，angle_degree 必须是数值类型")
    #     logging.info("*"*100)
    #     logging.info("\n")
    #     return flask.jsonify({
    #         "status": "error", 
    #         "message": "测试转向：参数错误，angle_degree 必须是合法数值（如 90、-45.5）"
    #     }), 200
    # try:
    if True:
        control_service_local.robot_controller.turn_a_angle_rad(np.radians(angle_degree), angle_degree)
        logging.info("转向完成")
        logging.info("\n")
        return flask.jsonify({
            "status": "success", 
            "message": "测试转向：测试完成"
        }), 200
    # except Exception as err:
    #     # 500 Internal Server Error：服务器内部错误（转向执行失败）
    #     logging.error(f"测试转向：执行失败，错误信息：{str(err)}")
    #     logging.info("*"*100)
    #     logging.info("\n")
    #     return flask.jsonify({
    #         "status": "error", 
    #         "message": f"测试转向：执行失败，错误信息：{str(err)}"
    #     }), 200




@app.route('/test_move', methods=['GET', 'POST'])
def test_move():
    """测试机器人平移功能"""
    global control_service_local
    logging.info("\n")
    logging.info("*"*100)
    logging.info("测试平移：收到请求，立即处理")
    # 获取参数（默认值30，自动转为数值类型）
    if flask.request.method == 'GET':
        data = dict(flask.request.args)
    elif flask.request.method == 'POST':
        data = flask.request.get_json()
    vector_x = data.get("vector_x", 1)
    vector_y = data.get("vector_y", 0)
    logging.info(f"测试转向：转向X={vector_x}, Y={vector_y}")
    # try:
    if True:
        vector_x = float(vector_x)
        vector_y = float(vector_y)
    # except ValueError:
    #     logging.error("测试平移：参数错误，vector_x/y 必须是数值类型")
    #     return flask.jsonify({
    #         "status": "error", 
    #         "message": "测试平移：参数错误，vector_x/y 必须是合法数值（如 0.5、-1.2）"
    #     }), 200

    # try:
    if True:
        control_service_local.robot_controller.move_a_vector_m((
            vector_x, vector_y, 0
        ))
        logging.info("平移完成")
        logging.info("\n")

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
    global control_service_local
    logging.info("\n")
    logging.info("*"*100)
    logging.info("测试取消导航任务：收到请求，立即处理")
    control_service_local.robot_controller.stop()
    logging.info("成功取消导航任务")
    logging.info("\n")
    return flask.jsonify({"status": "success", "message": "测试取消导航任务：执行完成"}), 200





if __name__ == '__main__':
    # 启动Flask服务
    app.run(host='0.0.0.0', port=config["local_service_port"])



