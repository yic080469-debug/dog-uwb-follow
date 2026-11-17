# ALX 双站 UWB 跟随（M20S / ROS2 Humble）

默认链路：ALX 双站采集/几何 → 分段角度标定 → 自有距离/方位控制器 → 执行闭锁 → M20S 辅助模式归一化轴指令 → 原厂避障 → 底盘。保留可选的外部 Humble Collision Monitor 后端。Following Server 和绕障规划暂不接入。采集器直接读取机载串口；独立新版网页服务端口读取共享端口注册表，不占用历史 HTTP 跟随服务端口。

## 当前交付边界

- `uwb_follow/` 保持无网络、无底盘输出的观察核心；`config.json.mode` 必须为 `shadow`，含义仅指这个核心的输出属性。
- `m20_follow/ros_node.py` 是独立的 ROS 执行适配器。默认 `execution.json.enabled=false`，包括退出时也不发送轴/速度；启动只发送心跳和运动状态查询。显式请求开启原厂避障可单独发送一次 Mode=2，须通过独占控制权与静止检查。
- 已绑定实际观察到的 ID：TagID=5435；A `/dev/ttyS1` AnchorID=5436；B `/dev/ttyS3` AnchorID=5435。标签与基站的 ID 命名空间独立，允许数值相同。
- A 朝后（yaw=180°）、B 朝前（yaw=0°）已由用户确认；安装平移仍为占位值。B 已记录单点参考修正，所有 `calibrated=false`，`distance_is_slant=null`。
- 首版控制只向前/转向：期望距离 1.5m、死区 0.2m、近距 1.0m 停止、先转向再前进；目标落在侧后方时停车等待。后站用于观测/切站，不自动倒走或追到身后。
- SI 候选初始上限 0.25m/s、0.25rad/s；原厂轴指令另限幅至最大绝对比例 0.1，实际换算参数待实测确认；执行层另有限速和从零起步斜坡，碰撞/丢失/失效停车立即生效，不经过减速斜坡。

## 协议与资料核对

用户提供《跟随套件开发资料.zip》内《单/双/四基站&信标/手环 规格书 V2.1》（2026-03）第 10–11 页给出 115200 8N1、`0x2001` 定位、37 字节、大端距离 cm、有符号角度 deg、全帧前 36 字节 XOR。原协议示例及解析器测试保留。规格书写 `VersionID=0x0100`，现场还实测到 `0x0102`，因此保留二者兼容；不把新版本猜作新布局。心跳 `0x2002` 同时接受现场的 `0x0102`。

该资料第 4 页说明可以测量 180°，但 120°内准确性更好，所以每站默认可靠窗为 ±60°、极限为 ±90°；这不代表全角度均可用于运动。资料中的 360°基站是另一系列，不能据压缩包内有该文档就认定现有两站是全向型号。

距离字段描述为“标签与基站间距离”，未充分说明现场固件俯仰角与斜距的准确关系；距离模型继续留待实测确认。现场曾见俯仰 +89°，现在超过默认 ±45°即拒绝该站观测，避免投影到虚假的近距离。该阈值也需要现场核对。

角度标定借鉴同系列 [ALX-AOA-FIT 七点测量思路](https://github.com/7l-ui/alx-aoa-skystar-f407-digital-key)，本仓库独立实现 CSV 统计/单调分段插值，没有搬运固件或未知授权的演示跟随车代码。碰撞监控使用 [Nav2 Humble 官方组件](https://github.com/ros-navigation/navigation2/tree/humble/nav2_collision_monitor)。M20S 编码参考仓库内[官方软件开发指南](../../docs/m20s_official/软件开发指南.pdf) §1.1、§1.2.1、§1.2.6、§1.3。

## 先运行只读观察

Linux 上在本目录执行：

```sh
python3 -B -m unittest discover -s tests -q
python3 -m uwb_follow --check-config
# 先用 fuser 核对串口占用；不要同时启动旧 uwb-drive 或另一个采集器。
fuser -v /dev/ttyS1 /dev/ttyS3
python3 -m uwb_follow --duration 15
python3 -m m20_follow.diagnose --ports ../../项目/config/default_ports.json --duration 30
```

原 `compose.yaml` 仍可在无网络容器中单独观察。新 ROS 栈用另一个 Compose 文件，两者不可同时打开串口。

## 角度与安装标定

1. 测量各站相对机体 `base_link` 的平移 xyz（m）、yaw/pitch/roll（deg）；前 +X、左 +Y、上 +Z。确认后站是否朝后，不能直接把 yaw 当成 0。
2. 每站至少七个已知角度位置（例如 −60/−40/−20/0/+20/+40/+60°），每个固定姿态至少 20 个样本，分别保存 CSV，列为 `true_deg,raw_deg`。角度为相对各站正面，不能直接拿机体方位填入。保持距离和高度可测，另外记录距离/俯仰以验证模型。
3. 生成候选表：`python3 -m m20_follow.calibrate A.csv --output A-candidate.json`。若确证左右符号相反，使用 `--invert`；`--offset` 必须为实测零偏。每组用中位数和 MAD 检查稳定性，表必须单调、覆盖至少 ±45°并包含 0°。
4. 将候选的 `azimuth_calibration`、符号/零偏填到对应站点；先符号和零偏、再查表，不能重复修正。超出实测区间时拒绝观测，不外推。保留独立的中间角度位置验证残差，不把拟合样本当作验收样本。
5. 验证距离模型、安装变换、两站一致性、遮挡和环绕覆盖后，才填写各站及总 `calibrated=true`。工具始终输出 `calibrated=false`，不会代替现场确认。前后站局部角度先转到机体坐标，再做融合/选择/切站平滑。

## 原厂辅助模式避障（当前默认）

`execution.json.avoidance_backend=native_assist`。协议使用 M20S APDU/ASDU，不发送 M20 basic_server 指令。M20S 官方指南 §1.2.2/1.2.5/1.2.6 列出：模式设置 `Type=0x00100002, Command=0x00500002, Items={"Mode":2}`；辅助模式轴指令 `Type=0x00100001, Command=0x00100002`，六轴字段为 [-1,1] 比例。导航真实速度指令 `Command=0x00110002` 仅用于保留的 `collision_monitor` 后端。

OOA 状态语义参考仓库内 [原厂辅助遥控说明](../../docs/m20_official/山猫M20开发者文档_2026-08-05/01-运动控制/25-辅助遥控.md)。该说明属于 M20 系列；现场 M20S 的 BasicStatus 确实包含 `OOA=0`，ROS 图也发现 `/OOA_STATUS [drdds/msg/StdStatus]`，但尚未实机验证 Mode=2 下传感器失效与避障行为。当前适配器读取官方长连接 BasicStatus 的 OOA，未把 M20 指令编码照搬进 M20S，也不把发现话题等同于完成避障验收。

原厂分支检查新鲜的 `Mode=2 / MotionState=17 / Gait=0x1001 / HES=0 / Charge=0 / Sleep=0 / OOA∈{1,2,3}`。OOA 0=未启动、1=空闲、2=未触发、3=避障中；缺失/未知/过期即不就绪。发送线程每 50ms 重新检查；模式、步态、急停、OOA 或链路失效增加故障代数并解除跟随，恢复后不自动重新武装。OOA=3 表示原厂正在处理障碍，控制器继续给出跟随意图，由原厂模块修正轴指令，不能将发送值称为实际运动速度；页面实测速度取自 MotionStatus。

网页“开启原厂辅助避障”调用 `POST /api/native/enable` → ROS `/uwb_follow/enable_native_avoidance`。该操作与启用跟随分开，要求跟随已解除、`exclusive=true`、模式为 0 或 2、基础步态、健康且连续静止至少 0.6s（X/Y/Yaw 速度均不超过 0.03，运动态间隔不超过 0.3s）。不从导航模式夺取控制权，不自动站起或换步态。请求只入队一次，发送前再次检查，最多排队 0.5s；发送后最多等 2s 的新 Mode=2+OOA 就绪反馈。HTTP 成功的 `native_mode_requested` 仅表示已排队，须查看 `native.mode_request` 与 `native.ready`。失败/超时不自动重发；解除跟随会取消未发送的模式请求，已发送模式不能撤回，解除也不会关闭原厂避障。

| 配置 | 默认 | 含义 |
|---|---|---|
| `exclusive` / `stop_verified` | false | 当前模式控制权交接 / 断指令与断连接停车已验收 |
| `native_avoidance_verified` | false | 该固件原厂避障、传感器故障处理、停止距离与实车外形已验收 |
| `axis_scale_confirmed` | false | 基础步态轴比例换算参数已实测确认 |
| `linear_full_scale_mps` / `angular_full_scale_rps` | null | 轴比例 1 对应的线/角速度；未知时不猜值，不能启用跟随 |
| `max_axis_fraction` | 0.1 | 调试阶段归一化比例硬上限，可降低，不可超过 0.1 |
| `enabled` | false | 是否允许跟随轴指令输出，网页不修改此值 |

换算为 `X=clamp(vx/linear_full_scale_mps,0,max_axis_fraction)`，`Yaw=clamp(wz/angular_full_scale_rps,±max_axis_fraction)`，其余轴为 0；未确认换算时发送端只允许零值。标定、独占控制权、停车与原厂避障验收、换算确认以及实时目标均满足后才能 arm，授权默认 30s、最大 60s。所有确认项表示现场事实，不能批量改成 true 代替验收。原厂分支不依赖本服务的 `/LIDAR/POINTS` 或 `sensor_geometry_confirmed`，启动时不运行外部 cloud_filter/Collision Monitor；原厂机载雷达、IMU 和里程计仍必须实际正常工作。不会用假点云或固定 OOA 绕过检查。

## 可选外部碰撞监控后端

切换 `avoidance_backend=collision_monitor` 并重新创建 follow/web 后，使用下文原有 Mode=1、真实速度指令与本地点云检查；原厂辅助模式按钮不可用。不进行运行中自动降级，原厂避障失效不会退回无避障运动。

## Humble 部署与控制接口

```sh
docker compose -f compose.ros.yaml config
docker compose -f compose.ros.yaml build
docker compose -f compose.ros.yaml up -d
docker compose -f compose.ros.yaml logs --tail 40
```

使用外部碰撞监控后端时，主机需提供与传感器一致的 `ROS_DOMAIN_ID`、可读的两路原始 UART、正确的 `/LIDAR/POINTS` 和该消息时间戳下到 `base_link` 的 TF。UID/GID 与串口组按实机填写。使用独立只读容器、无自动重启和主机 DDS 网络；没有修改现有 ROS1 Point-LIO、平台接口或底盘服务。

外部碰撞监控后端的 `cloud_filter` 将原始点云在采样时刻变换到 `base_link`，过滤自体矩形和高度。`collision_monitor.yaml` 同时提供过滤器和碰撞参数：自体半长/半宽暂为 0.65/0.35m；停止区 ±0.9/±0.55m；减速区 ±1.3/±0.75m；z 范围 −0.35..1.5m。这些是**待实测模板**，z 相对 `base_link` 原点而非地面。必须核对身体、摆腿、地面高度、低矮障碍和雷达盲区；同改过滤器与监控器的高度范围。`sensor_geometry_confirmed=false` 会阻止武装。

Humble 采用 `max_points: 0`（区内至少一个点触发），不是新版本的 `min_points`。默认减速比例 0.3。点云已在采样时间变换，`base_shift_correction=false` 不要求臆造 `odom` TF；时延限制 200ms，运动引起的位移误差需要包含在停止余量中。监控器 `stop_pub_timeout=86400` 保持长时间零速反馈，避免保持距离时因停止发布零速而误判断流。

| ROS2 名称 | 类型 | 用途 |
|---|---|---|
| `/uwb_follow/cmd_vel_raw` | `geometry_msgs/msg/Twist` | SI 控制器候选；外部后端进入碰撞监控，原厂后端仅作观测 |
| `/uwb_follow/obstacles` | `sensor_msgs/msg/PointCloud2` | 已变换和自滤波的障碍点云 |
| `/uwb_follow/cmd_vel_filtered` | `geometry_msgs/msg/Twist` | 监控器过滤结果，不直接接底盘 |
| `/uwb_follow/status` | `std_msgs/msg/String` JSON | 候选、请求值、实际最近发送值、状态及闭锁原因 |
| `/uwb_follow/arm` | `std_srvs/srv/Trigger` | 前置检查通过后一次性武装，默认 30s、最大 60s |
| `/uwb_follow/disarm` | `std_srvs/srv/Trigger` | 立即解除武装并取消未发送模式请求 |
| `/uwb_follow/enable_native_avoidance` | `std_srvs/srv/Trigger` | 独占控制权/静止检查后单次请求 Mode=2 |

外部碰撞监控后端下，`enabled=false` 时，即使调用 arm 也失败。实施运动前须完成实测标定、唯一控制器交接、底盘断指令/断连接停车测试及传感器几何验收，再在 `execution.json` 中分别确认 `enabled`、`exclusive`、`stop_verified`、`sensor_geometry_confirmed`。这些开关是现场事实的确认，不会自动夺取控制权；系统不能从本机 ROS 图证明其他主机没有控制器。

外部后端要求底盘已由现场操作员置于 Mode=1、MotionState=17、Gait=0x3002、HES=0，且状态新鲜后，才能调用 `ros2 service call /uwb_follow/arm std_srvs/srv/Trigger '{}'`。本实现不自动站起、不切步态、不定时续 Mode；仅原厂后端显式请求可单次切 Mode=2。模式丢失或链路失效锁存解除武装，恢复数据后也必须重新武装。超时租约同理。旧网页控制台仍对应旧单站执行器，不应与本栈一起启用。

## 执行保护及模式排查

### 新版独立网页服务

现场入口：`http://10.21.33.205:8771/`，容器 `m20-uwb-web`，源码 `m20_follow/web.py` 与 `web.html`。端口从 `项目/config/default_ports.json.uwb_follow_web` 读取。网页显示 A/B 两站原始距离、水平/俯仰、身份、帧率、数据年龄，以及目标、候选/请求/最近发送速度、机体状态与避障状态。目标未经标定时不显示推算机体坐标。

该服务只订阅 `/uwb_follow/status` 并调用 arm/disarm、原厂辅助模式与下述限时直线测试 Trigger；没有串口设备、底盘 TCP 客户端、配置写入或 shell 控制入口。网页不能开启 `execution.enabled` 或更改完整跟随验收项。默认完整执行关闭时，“启用跟随”禁用，HTTP arm 返回 409；独立测试使用专用门禁。“解除跟随”和“停止跟随”均撤销本节点授权，不等同于底盘硬急停。

| 方法 | 路径 | 返回/语义 |
|---|---|---|
| GET | `/` | 中文控制台，每秒刷新 |
| GET | `/api/status` | 200；`service/fresh/status_age_s/producer_age_s/status`，完整 ROS 报告在 status 内，双站数据在 `status.telemetry.anchors` |
| GET | `/healthz` | 状态接收年龄及生产时间年龄均 ≤2.5s 返回 200，否则 503；不以标签有效性决定服务存活 |
| POST | `/api/arm` | 空请求体；先拒绝过期状态/执行关闭，再交给 ROS 执行门；成功 200，拒绝 409 |
| POST | `/api/disarm` | 空请求体；状态超时或其他指令等待时仍可调用；停止完整跟随及直线测试并使网页测试租约失效 |
| POST | `/api/native/enable` | 空请求体；要求状态新鲜且原厂后端，通过节点/发送线程复核后单次请求模式，成功排队 200、闭锁 409 |

POST 需网页提供的 `X-UWB-CSRF`，浏览器 Origin 必须与 Host 相同，无 CORS；这是可信局域网操作台，未配置身份认证或 TLS，不作为公网接口。接口未就绪、并发指令或响应超时均返回明确原因；Trigger 无法取消已送达服务端的请求，响应超时表示结果待确认，需核对实时状态，不自动重试/续约。页面离线时保留历史数据并标记超时，禁用启用按钮。

`compose.ros.yaml` 同时启动 follow/web。两者使用同一 ROS 域与主机网络；follow 设置 `ipc: shareable`，web 使用 `ipc: service:follow` 共享其 DDS 内存，避免独立 IPC 下发现节点但收不到消息。运行时重新创建 follow 后需同步重新创建 web；直接操作容器时应遵守该依赖，优先使用 Compose。两者均无自动重启，主机重启后手动 `docker compose -f compose.ros.yaml up -d`。停止单独网页：`docker compose -f compose.ros.yaml stop web`，不会接管旧 8770 控制台。

隔离 ROS 网页测试：`ROS_DOMAIN_ID=92 python3 tests/integration_web.py`。测试使用本机假 Trigger 服务及随机 HTTP 端口，无硬件连接；验证 ROS 数据、执行关闭拒绝、执行门拒绝、解除调用及状态过期。

2026-11-09 新服务现场验收：`/healthz` 200、容器 healthy；双站约 40Hz；HTTP arm 409 `execution_disabled`、disarm 200 `operator_disarmed`；`enabled=false/armed=false/last_sent=null`。浏览器已核对双站实时数据、观察模式及启用按钮禁用。159 项 Linux 离线测试、2 项 Humble 管线测试、1 项 ROS 网页测试通过；运动与现场标定仍未验收。

- 官方连接每 0.5s 发心跳/运动状态查询；按 BasicStatus 与 MotionStatus 分别验龄，超过 0.8s 拒绝非零。每 0.05s 的发送前再次验证模式、运动态、步态、硬急停和故障代数。
- 目标数据最大 300ms，候选最大 200ms；外部后端的滤后速度及点云各最大 200ms；监控器生命周期须为 active。ROS 图发现 raw/filter/obstacles 多个发布源会闭锁。
- **外部后端 Humble 的 source_timeout 本身不等于断流停车。** 本版本执行门额外检查点云、生命周期及过滤输出，禁止把缺数据当成无障碍。
- 外部后端滤后速度只能缩小候选的各分量，不得生成反向/新增运动。执行线程内 200ms 上游看门狗处理 ROS 主循环卡住；整个进程/网络死亡还依赖底盘自身停车，因此 `stop_verified` 默认关闭。
- 每次模式/运动态/步态/急停/通信变化记录 `robot_state_change` 与单调时钟。旧执行器日志约 60s 掉模式只构成线索，官方手册未给出已确认的“60s 租约”语义，不能把重复 Mode=1 当修复结论。
- 排查时用 `diagnose` 记录持续状态，核对机器人端/中继端同一时刻日志、遥控器操作、控制连接和其他导航发布源。没有再现 1→0 且没有对端控制来源证据时，根因仍为未确认。

## 测试与验收

离线测试覆盖 ALX 拆包/心跳/版本/身份/序号、断流重捕获、坐标转换/融合/切站、极端仰角、七点标定、速度状态机、模式瞬变锁存、过滤器只减不增、执行看门狗和观察连接无速度输出。

Humble 镜像中运行独立域合成测试（loopback 假底盘，无真实串口）：

```sh
ROS_DOMAIN_ID=91 PYTHONPATH=/app:/app/tests python3 /app/tests/integration_humble.py
```

该测试文件由源码测试目录挂载进镜像，或在仓库部署目录执行；生产镜像不打包测试。它使用真实 Collision Monitor 和 M20S TCP 工作线程，检查障碍停车、目标超时、点云超时、模式失效与禁止自动再武装。离线/合成结果不能替代身体外形、转向方向、停止距离、控制权交接和连续低速跟随的实机验收。

## 2026-11-09 初版外部碰撞监控部署记录（历史）

新版本已在 205 的独立目录 `/home/cat/uwb-follow-v2-20261109` 及容器 `m20-uwb-humble` 运行，镜像 `m20-uwb-humble:0.1.0`。旧 `/home/cat/uwb-follow` 未覆盖，旧 uwb-follow/uwb-drive 容器仍停止。新容器无自动重启，重启主机后需按本说明手动启动观察。停止新观察栈可在新目录的 `robot/uwb_follow` 下执行 `docker compose -f compose.ros.yaml down`。

现场观察两站约 39–40Hz，官方状态连接工作，Collision Monitor active，`enabled=false` / `armed=false` / `last_sent=null`。当前 `/LIDAR/POINTS` 查询到 0 个发布者，`cloud_age_s=null`，因此真实传感器输入尚未接通；出现的 DDS 反序列化提示另行保留为排查线索，尚未认定为无数据的根因。不得用合成点云在真实 DDS 域绕过该闭锁。

152 项原生 Linux 离线测试、2 项隔离 Humble 集成测试通过。现场安装/距离模型/角度、点云发布源与 TF/外形、底层断指令停车、控制权交接和连续低速运动仍未验收。模式掉回 0 的机制仍需对端日志/现场复现确认。

## 2026-11-09 原厂辅助分支部署验收

已在原 205 目录/容器更新并选择 native_assist，网页仍为 8771。171 项 Linux 离线测试、2 项原有 Collision Monitor 集成测试、1 项原厂分支集成测试和 1 项 ROS 网页测试通过。原厂分支集成测试使用隔离 DDS 域与假底盘，验证模式单次发送、归一化轴输出、无本地雷达依赖、OOA 失效停车与不自动再武装、目标超时和发送线程看门狗，不证明真实固件已完成避障验收。

现场 `/healthz` 200、容器 healthy、双站约 38–40Hz；`Mode=0/OOA=0` 的原厂状态真实可读。`POST /api/native/enable` 返回 409 `exclusive_control_unconfirmed`，arm 返回 409 `execution_disabled`，disarm 返回 200。所有现场确认项仍为 false，轴满量程仍为 null；`enabled=false/armed=false/last_sent=null/last_wire=null`，未发送实机模式切换或轴指令。原厂避障开启、轴换算与现场标定/低速跟随仍待验收。

## 2026-11-09 B 前向 2 米单点参考修正

用户确认 B 天线朝车头、A 朝车尾；配置 yaw 分别为 0°/180°。按当前标签在 B 正前方 2m、与天线同高且无遮挡的用户参考，16:59:24 起以网页最新状态约 1Hz 采样 31 个不同序号的新鲜样本。原始中位数为距离 2.33m、水平 −1°、俯仰 +23°，因此 B 应用 `distance_offset_m=-0.33`、`azimuth_offset_deg=1`、`elevation_offset_deg=-23`。记录与限制见 [单点参考记录](calibration/B-reference-20261109.json)。不沿用上一轮 −6°/2.47m/+19°作为当前基准，也不自动追零；两轮差异说明仍需独立位置与稳定性验证。

`distance_offset_m` 为每站可选有限数，旧配置默认 0。处理顺序为原始距离加偏移、水平符号/零偏、俯仰零偏，再进行角度查表、距离模型投影及安装变换。原始非正距离及修正后非正/越界距离被拒绝，不钳制为最小距离。此处是常量单点修正，不代表已确认比例误差、完整俯仰安装角或距离模型，后续多点实测可覆盖该参考。

状态中原 `distance_m/azimuth_deg/elevation_deg` 始终保持原始值；新增 `reference_adjusted`（角度查表前的修正值）、`reference_offsets`、`mount_yaw_deg` 和 `calibrated`。修正预览仅对身份匹配、原始数据年龄不超过 freshness_ms 的帧提供，否则为 null。网页对应显示原始值、参考修正值及完整标定状态。预览不生成有效目标，不解除标定闭锁。A 尚未做零点/距离修正；安装平移和距离模型仍未知，所有 calibrated 保持 false，执行输出保持关闭。

部署后 17:09:49–17:10:09 的 20 个新鲜样本显示原始距离中位数变为 2.11m、水平 −1.5°、俯仰 +4.5°，修正后为 1.78m/−0.5°/−18.5°；原始俯仰范围 −31°..+26°。此次复测未重新确认物理摆位，不能将变化归因于某一种硬件故障；结果表明静态偏移已生效，但复测精度和稳定性尚未通过，不自动追零或据此标记完整标定。

<a id="b-前站直线跟随测试"></a>

## B 前站跟随与转向测试

为现场分步验收新增独立测试门，`execution.straight_test_enabled=true` 开放网页测试入口；完整执行 `enabled` 必须为 false，后端必须为 native_assist。启动服务、刷新网页、勾选确认、准备测试和切换辅助模式都不会启动行走。所有既有 calibrated、stop_verified、axis_scale_confirmed、native_avoidance_verified 保持原值；此模式不证明这些项目已验收。

1. 现场让机器人站立静止、基础步态，暂停导航和其他运动控制，遥控杆回中；人员在旁可实体急停。
2. 标签置于 B 前方，建议参考修正距离 2–3m、同天线高度。页面勾选现场条件，再点击“确认现场并准备测试（不行走）”；本次控制权确认只在内存有效 60s。
3. 点击“开启原厂辅助避障”，等待 Mode=2、OOA∈1/2/3 及状态就绪。不会自动站起、切步态或循环夺取模式。
4. 点击“启动跟随测试 · 10 秒”，保持当前网页在前台，携标签缓慢移动。修正距离≤1.7m 时停止前进；超过时前进轴为 `min(0.3, max(0, (distance-1.7)*0.3))` 再乘以 `max(0,1-|水平角|/20)`，增加斜率≤0.2/s。只前进、不倒退、不横移；比例不是 m/s，未知 SI 等效速度保持 null。实际速度反馈超过纵向0.3m/s、横向0.08m/s或角速度0.3rad/s即撤销测试。
5. “停止跟随”立即请求撤销并发送零轴；10s 到期、网页心跳间隔超过0.8s、目标失效、机器人状态变化或发送看门狗超时也会撤销。恢复标签/网络不会自动重启。发送线程故障闭锁后需重新准备；请以实时授权、最近轴指令和实测速度一起判断停车。

B 必须身份匹配、读线程正常、重捕获完成、原始与已接受定位数据年龄均≤300ms。允许的修正值区域为距离0.5–4m、水平±45°、俯仰±35°；进入区域连续稳定0.6s才可启动。距离突跳超过 `0.35m+1.5m/s*采样间隔` 撤销测试，越界也撤销。距离以 B 天线为参考，尚未换算机体中心。安装平移/多点标定尚未完成，不支持 A/B 切站。原厂反馈就绪不等于原厂避障实测已验收。

用户已确认B角度“正前方约0°、左正右负”。原厂手册1.2.4的Yaw轴采用右手坐标系，因此正水平角输出正Yaw、负角输出负Yaw。±5°内转向立即归零；其余为 `sign(angle)*min(0.05,(|angle|-5)*0.002)`，比例幅度增加≤0.08/s，换向时从零增加。偏角达到20°立即停止前进、先转向，须回到12°内才释放该闭锁；转向同时前进时还按角度降低前进比例。距离≤1m或尚无首次网页心跳时双轴均为零。转向轴初始上限5%独立于前进轴30%；实机转向响应/方向仍由用户低比例验收，角度符号确认不等于幅值误差或完整标定验收。

| HTTP POST / ROS Trigger | 语义 |
|---|---|
| `/api/test/prepare` / `/uwb_follow/prepare_test` | 空请求体，HTTP 另要求 `X-UWB-Test-Confirm: scene-ready-exclusive-control`，临时记录现场确认，不修改配置 |
| `/api/test/start` / `/uwb_follow/start_test` | 复核节点状态后启动10s测试，成功返回网页专用 `lease`；重复启动不延长运行时间 |
| `/api/test/heartbeat` / `/uwb_follow/heartbeat_test` | HTTP 要求 `X-UWB-Test-Lease` 匹配；网页每250ms调用，只保活原10s期限，不延长截止时间 |
| `/api/disarm` / `/uwb_follow/disarm` | 撤销两种跟随，作废网页租约，停止不受启用指令的互斥锁阻挡 |

所有 HTTP POST 继续要求 CSRF/同源/空请求体。未收到启动后第一条网页心跳前只发送零轴；启动响应超时不会获得心跳租约。网页刷新、隐藏或关闭后不会自动接续旧测试。ROS循环200ms看门狗、0.8s网页心跳与10s截止在同一个底盘TCP发送线程再核对；任何失效锁存，仍需真实底盘断进程/断网络停车验收。状态增加 `test.available/active/reason/blockers/remaining_s/axis_fraction/distance_m`；另显示 `yaw_fraction/max_yaw_fraction/bearing_deg/turn_first/bearing_convention`，scope=`B_front_forward_and_turn`。完整跟随字段不被改写为测试已通过。保留旧模块/配置名称`straight_test`和原有HTTP路径，兼容既有部署。

隔离测试：`ROS_DOMAIN_ID=95 PYTHONPATH=robot/uwb_follow:robot/uwb_follow/tests python3 robot/uwb_follow/tests/integration_straight.py`。使用合成 B 串口和 loopback 假底盘，验证完整执行/标定关闭时专用测试链路、准备和模式请求无轴输出、首次网页心跳、目标断流、手动停止、OOA失效及ROS循环卡顿停车。无真实硬件连接，现场连续运动与停止距离待用户测试。

### 测试日志与下载

每次成功启动生成独立UTF-8 JSONL文件，网页“测试日志”可下载；无实机测试时列表为空。Compose将主机`robot/uwb_follow/test_logs/`挂载到follow的`/app/test_logs:rw`、web的同路径只读，环境变量`UWB_TEST_LOG_DIR`指定该目录，容器重建保留文件。首次部署须创建主机目录并确保属主/组与`UWB_UID/UWB_GID`一致；目录已加入Git忽略。独立测试默认使用`/tmp/uwb-follow-test-logs`。

记录`start/sample/stop_requested/end`事件，每行有UTC与单调时钟。开始行记录控制器、标签/基站ID、参考偏移、期限与轴限幅；约10Hz采样B原始/修正观测、数据年龄、目标原因、请求X/Yaw、最近真实发送的`last_wire`、底盘模式/运动态/步态/OOA/急停、通信年龄和实测vx/vy/wz。手动或异常停止后继续采样1s，记录发送回零与反馈，再结束文件；重新测试或进程退出也关闭前一文件。它是采样日志，不是完整TCP抓包，也不将软件回零等同实体已停车；无end事件可用于辨认中断，但仍需结合实际状态核实。

保留最近20次，每文件最大5MiB。开始日志写入失败会拒绝启动，测试中写入失败会撤销并归零，状态`test.log_error`给出原因；日志不能写入时不继续测试。文件只记录测试数据，不含网页令牌、SSH凭据。`GET /api/test/logs`返回`logs:[{name,bytes,modified_unix,download}]`，`GET /api/test/logs/<name>`下载JSONL，只接受受控文件名、拒绝路径穿越与符号链接。当前运行日志可下载快照，完整停止记录请在停止1s后再下载。
