# UWB 跟随 HTTP API v1

设备现有 Web 服务同时提供机器调用接口，不新增端口。端口由 `config/default_ports.json` 的 `uwb_follow_web` 统一配置。当前部署基地址为 `http://10.21.33.205:8771`。

## 配置与鉴权

三个 v1 接口均要求 `Authorization: Bearer <接口密钥>`。网页仍使用 CSRF；网页 token 不能用于 v1 API。生产密钥不得提交 Git、出现在日志或前端源码中。

在设备 `robot/uwb_follow/.secrets/token` 保存至少32个可打印 ASCII 字符的随机密钥（建议 `secrets.token_urlsafe(32)`），目录权限700、文件600，所有者与 Compose 的 `UWB_UID` 相同。Compose 仅向 web 容器只读挂载该目录；环境变量 `UWB_FOLLOW_API_TOKEN_FILE=/run/uwb-api/token` 指定密钥文件。密钥在 web 启动时读取，轮换后重启 web。未配置时 v1 返回503 `api_not_configured`，原网页不受影响。此接口面向受信设备网络；跨网络接入由网关提供 HTTPS。

## 接口

| 方法 | 路径 | 请求体 | 用途 |
| --- | --- | --- | --- |
| POST | `/api/v1/follow/start` | `{"scene_ready":true}` | 确认现场可运行，在 ROS 单线程回调内准备并启动持续跟随 |
| POST | `/api/v1/follow/stop` | 空体或 `{}` | 停止并提交轴归零，重复调用仍成功 |
| GET | `/api/v1/follow/status` | 无 | 查询状态、活动、信标、阻塞原因和输出 |

有请求体时必须使用 `Content-Type: application/json`，请求体最大4096字节。不接受其他字段或分块传输。`scene_ready` 必须是 JSON 布尔值 true，表示调用方确认现场已就绪且独占运动控制。启动复用现有底盘、模式、信标等检查；不会自动切换底盘模式或跳过原生避障条件。底盘尚未准备好时，先通过原控制页面完成避障/模式准备，再调用启动。

启动成功：
```json
{"success":true,"message":"test_started","state":"running","acknowledgement":"controller","status_url":"/api/v1/follow/status"}
```
已运行时返回成功和 `message=already_running`，不会重建日志或重置控制状态。停止成功返回 `state=stopped`、`message=operator_disarmed`，表示控制器确认接收并执行停机逻辑，不能据此宣称物理速度已为零。

| HTTP | 含义 |
| --- | --- |
| 200 | 控制器确认成功，或新鲜状态查询成功 |
| 400 | 请求体或参数错误 |
| 401 | 缺失或错误 Bearer Token |
| 409 | 启动条件不满足、命令正在执行或操作被停止打断；检查 message |
| 503 | 密钥未配置、ROS 服务不可用，或状态查询数据过期 |
| 504 | ROS 响应超时或结果异常；`state=unknown`，结果未确认 |

启动和网页命令共用并发锁，停止不等待该锁。启动过程中收到网页/API 停止时，停止优先。超时后查询状态，不盲目自动重发启动。客户端断网/退出不停止本地跟随；服务重启不自动恢复跟随。

## 状态字段

- `state`：`running` / `stopped` / `fault` / `unknown`。启动状态与实际运动分开表示。
- `activity`：`advancing`（前进）、`rear_turn`（掉头）、`searching`（侧向搜索）、`aligning`（对准）、`waiting_target`（等待目标）、`holding`（保持）、`idle`、`unknown`。掉头/搜索中的暂停也保留对应活动，细节见 phase、reason 和输出。
- `active`：跟随是否启动；状态过期时为 null。
- `fresh`、`status_age_s`、`producer_age_s`：数据新鲜度；过期数据不代表当前运动状态。
- `reason`、`blockers`：控制器原因与启动阻塞原因原始码。
- `target`：距离、水平角、目标原因与 A/B 基站信息。
- `output.forward_fraction` / `yaw_fraction`：控制器最近报告的指令比例，非实测速度；过期时仅供诊断。
- `rear_turn` / `side_search`：当前动作阶段和进度。
- `robot`：底盘就绪、模式、避障后端及原生避障反馈。

状态约每秒发布一次；POST 的控制器确认可能先于状态更新。等待新鲜状态更新后再判断运动情况。0.5米停车、60%～90%自适应前进和掉头150°前90%／之后70%等策略仍由本地控制器执行。

## Python 调用示例

```python
import os
import requests

base = os.environ["UWB_FOLLOW_URL"].rstrip("/")
headers = {"Authorization": "Bearer " + os.environ["UWB_FOLLOW_TOKEN"]}

# 查询不会触发运动
response = requests.get(base + "/api/v1/follow/status", headers=headers, timeout=5)
print(response.status_code, response.json())

# 现场就绪后，由业务明确发起；不要在程序导入或自动重试中调用
# response = requests.post(base + "/api/v1/follow/start", headers=headers,
#                          json={"scene_ready": True}, timeout=5)
# response = requests.post(base + "/api/v1/follow/stop", headers=headers, timeout=5)
# print(response.status_code, response.json())
```

现有 `/api/status`、`/api/test/*`、`/api/disarm` 及网页继续兼容。此 API 未将接口密钥视为网页 CSRF 的替代品；仅在 v1 路由生效。
