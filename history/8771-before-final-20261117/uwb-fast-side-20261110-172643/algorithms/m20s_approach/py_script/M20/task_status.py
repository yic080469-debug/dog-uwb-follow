from enum import Enum



class taskType(Enum):
    global_search = "1"
    local_approach = "2"


class taskStatus(Enum):
    stopped = "-1" # 线程已终止
    waiting = "0" # 待机
    global_search_running = "1" # 正在全局搜寻
    global_search_success = "2" # 全局搜寻成功
    global_search_suspend = "3" # 全局搜寻中止
    # local_search_running = "4" # 正在局部搜寻
    local_approach_running = "5" # 正在局部逼近
    local_approach_succcess = "6" # 局部逼近成功
    local_approach_failed = "7" # 局部逼近失败
    local_approach_suspend = "8" # 局部逼近任务中止


# 状态机的统一展示元数据（后端 API 与调试台共用）
status_meta = {
    "-1": {
        "label": "线程已终止",
        "desc": "算法线程已退出",
        "color": "#94a3b8",
        "stage": 0,
    },
    "0": {
        "label": "待机就绪",
        "desc": "无活动任务，底盘静止待命",
        "color": "#10b981",
        "stage": 0,
    },
    "1": {
        "label": "全局多视角搜寻中",
        "desc": "前/左/右三路广角相机轮询扫描目标",
        "color": "#38bdf8",
        "stage": 1,
    },
    "2": {
        "label": "全局搜寻成功",
        "desc": "已锁定目标，正在转向对准并切入局部逼近",
        "color": "#60a5fa",
        "stage": 2,
    },
    "3": {
        "label": "全局搜寻中止",
        "desc": "全局搜寻任务被手动中止",
        "color": "#f59e0b",
        "stage": 2,
    },
    "4": {
        "label": "局部盲区搜寻中",
        "desc": "深度相机跟丢，小幅摆头避开盲区重新捕捉",
        "color": "#fb923c",
        "stage": 3,
    },
    "5": {
        "label": "局部逼近推进中",
        "desc": "深度相机锁定目标，正在旋转对齐并向前推进",
        "color": "#38bdf8",
        "stage": 3,
    },
    "6": {
        "label": "局部逼近成功",
        "desc": "已正对目标并平稳停在期望距离",
        "color": "#10b981",
        "stage": 4,
    },
    "7": {
        "label": "局部逼近超时失败",
        "desc": "目标丢失超过阈值时间仍未重新找到",
        "color": "#ef4444",
        "stage": 4,
    },
    "8": {
        "label": "局部逼近中止",
        "desc": "局部逼近任务被手动停止",
        "color": "#f59e0b",
        "stage": 4,
    },
}


def get_status_meta(code) -> dict:
    return status_meta.get(str(code), {
        "label": f"状态码 {code}",
        "desc": "",
        "color": "#94a3b8",
        "stage": 0,
    })



# 单例装饰器
def singleton(cls):
    _instance = {}
    def wrapper(*args, **kwargs):
        if cls not in _instance:
            _instance[cls] = cls(*args, **kwargs)
        return _instance[cls]
    return wrapper



# 应用装饰器实现单例
@singleton
class taskInfo:
    def __init__(self):
        self.task_id = None
        self.task_type = taskType.local_approach
        self.status = taskStatus.waiting
        self.start_time = ""
        self.stop_time = ""
        self.alg_type = None


    def update_task_id(self, task_id):
        self.task_id = task_id




