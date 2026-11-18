# 机器狗 UWB 自动跟随：8771运行版本备份

这是2026年11月16日从狗端**正在运行的容器**取回的源码和实际配置，并非旧目录的备份副本。GitHub仓库为私有。

- 原始快照镜像标签：`m20-uwb-humble:turn-forward10-20261116`。
- 原始快照镜像ID：`sha256:52b1c3af74f2bf6057a238e5314b4cf2de67627b6e541ae46a113fbd7fee36cb`。
- 网页端口：8771，共用一套跟随算法，可选择常规或辅助模式。
- 已包含同时前进与转向修复、稳定前侧目标的10%转向前进辅助。
- 已新增8771网页“跟随模式”选择：辅助模式（模式2、自带避障）、常规模式（模式0、基础步态、不启用辅助避障）或常规模式（楼梯，模式0、步态0x1003、不启用辅助避障）。选择保存在狗端auto_state/follow_mode.json，重启保留；默认辅助模式。
- 首次基线仍保存在标签`snapshot-8771-20261116`，原始抓取清单与部署快照保留供比对。

## 内容

| 路径 | 内容 |
|---|---|
| `m20_follow/` | 实际运行的控制、自动跟随、转向搜索、网页与传输源码 |
| `uwb_follow/` | 实际运行的UWB通信、定位、配置及公共逻辑 |
| 根目录JSON/YAML/XML和`follow.launch.py` | 当前绑定手环、串口、端口、执行和自动启动配置 |
| `deployment/snapshot-manifest.json` | 抓取时间、运行镜像和文件SHA-256清单；31个运行源码文件已与狗端再次校验 |
| `deployment/compose.live.yaml`、`Dockerfile.live` | 狗端原有部署文件，保留原始路径 |
| `deployment/stop-state.json` | 抓取时的持久停止状态快照 |
| `deployment/*NOTES.md`、`*FIX.md`、`*DEPLOYED.json` | 最近两次修复的说明和部署记录 |
| `Dockerfile`、`compose.yaml` | 适配当前独立仓库目录的重建文件 |
| `tests/` | 容器内既有测试、近期修复的相关回归测试和冒烟检查 |

没有上传SSH密码或GitHub凭据。当前源码位于仓库根目录；历史大镜像、历史日志和缓存的完整原始文件保存在私有Release分卷中。从源码重建时需要ROS基础镜像和软件包源。

## 当前跟随逻辑

识别绑定手环并通过稳定定位和底盘就绪检查后，自动准备所选模式并开始跟随。正常前进由目标速度和距离决定；转向可同时输出前进与转向比例。已确认前方/前侧目标、两基站距离均大于1.5米且定位新鲜时，可加入10%的转向前进辅助。10%是归一化指令比例，实际位移速度尚未标定。

后方掉头、方向不确定和手环丢失时不授予此小前进辅助；盲搜仍为零前进。实际转向效果需要现场验证。持续丢失目标会停车并回到等待。急停及显式停止遵守现有锁定状态。此备份保留当前行为和已知限制，没有借备份修改跟随逻辑。

`config.json`中的`shadow`和`execution.json`中的`enabled=false`是现有部署的真实值：当前8771通过单独的跟随控制路径运行，受`straight_test_enabled`和`auto_follow.json`等控制，不能仅依据这两个字段推断自动跟随关闭。

## 相关验证

最近的10%辅助版本在本地和隔离候选镜像内均通过77项相关测试及候选行为冒烟检查。本仓库抓取后再次运行以下检查；它们不连接狗端、不执行实机运动：

```sh
python -m pytest -q tests/test_turn_forward.py tests/test_combined_axes.py tests/test_native.py -k 'not settings_reject_unknown_units_and_unconfirmed_values'
PYTHONPATH=. python tests/candidate_smoke.py
```

一个依赖原仓库目录布局的配置用例被排除。容器内其他旧测试按原样保存，没有据此宣称完整旧测试集通过。

## 从该仓库重建

在狗端Linux/ARM64上使用Docker Compose。根目录`compose.yaml`只调整了构建路径和端口配置文件路径；原始部署文件保存在`deployment/compose.live.yaml`。串口仍为`/dev/ttyS1`、`/dev/ttyS3`，底盘地址及手环绑定保留实际配置。

```sh
mkdir -p auto_state test_logs
cp deployment/stop-state.json auto_state/stop.json
docker compose -f compose.yaml config --quiet
docker compose -f compose.yaml build follow
docker compose -f compose.yaml up -d --no-build
```

以上是恢复部署操作，不是备份操作。本次Git备份没有在狗端执行这些命令。恢复前应停止同名旧服务并确认底盘静止；该配置保留自动跟随许可，部署后满足定位及就绪条件会自动开始跟随。

源码重建会生成新的镜像ID，不保证与原镜像逐字节一致；原运行镜像ID和原Compose保留在部署清单中，旧版完整镜像已归档至私有Release，可按history/README.md恢复。

## 2026-11-17 模式选择

打开8771网页，在“跟随模式”选择框中选择后点击“保存并应用”。服务先撤销运动指令，再保存选择；等底盘静止、手环定位及模式反馈就绪后按现有自动跟随许可启动。急停或明确停止锁定不会因选择模式而解除。常规模式不要求OOA辅助避障状态；辅助模式仍要求原厂避障就绪。两种模式保留站立/基础步态、急停、充电/休眠、定位/距离、反馈时效、指令看门狗与故障代次检查。

新增接口：`POST /api/follow/mode/assist`和`POST /api/follow/mode/normal`，沿用网页CSRF与新鲜状态检查，不新增端口。`/api/status`中`follow_mode`报告保存选择、目标模式、当前模式和避障方式。底盘仅在确认静止后请求切换。普通人工模式接管暂时让权后重新识别手环，无需每次网页重新允许。

验证：128项模式、控制、传输及网页接口相关测试通过；网页JS语法、模式选择交互和候选行为冒烟检查通过。部分保留旧测试未纳入本次验证，实机常规模式的行走效果待现场测试。

```sh
python -m pytest -q tests/test_follow_mode.py tests/test_mode_web.py tests/test_turn_forward.py tests/test_combined_axes.py tests/test_native.py -k 'not settings_reject_unknown_units_and_unconfirmed_values'
node tests/check_mode_web.cjs
```

已于2026年11月17日15:05（香港时间）部署到狗端，运行镜像`m20-uwb-humble:selectable-mode-20261117`。部署记录见`deployment/SELECTABLE_MODE_DEPLOYED.json`，部署时生成的备份原位于`/home/cat/uwb8771-releases/selectable-mode-20261117/backup`，现已完整归档至私有Release。两个容器正常、Web健康、重启次数为零；源码哈希与候选一致，原配置和持久停止状态保持。上线时默认选择辅助模式、等待手环，未主动发送实机运动或切换模式指令。原始清单哈希对应基线，新增修改应以Git提交及本次部署记录为准。

## 最终版与历史备份归档

用户确认当前8771为最终版，Git标签`final-8771-20261117`。最终版源码在仓库根目录，实际狗端Compose和持久状态快照位于`deployment/compose.final.yaml`、`deployment/final-follow_mode.json`和`deployment/final-stop.json`。历史备份移交私有仓库，源码见`history/`，完整镜像包见私有Release `8771-history-archive-20261117`，恢复方式见`history/README.md`。2026年11月18日已确认Git提交及6个Release附件完整，附件SHA-256全部匹配；本地恢复并校验了全部2567个原始文件。随后从狗端删除30个历史目录、22个散落备份文件（目录内合计2567个原始文件、4039861201字节）及75个无容器使用的旧8771镜像标签。清理前再次逐文件核对归档哈希，清理后确认最终版两个容器未重启、运行文件未改变、8771状态新鲜。上传和清理凭据见deployment/HISTORY_RELEASE_VERIFIED.json及deployment/HISTORY_CLEANUP_20261118.json；以后不再在狗端新增备份。

## 2026-11-18 取消最大识别/跟随距离门限

两个基站的`max_range_m`均设为`null`，表示不设置软件最大距离。移除正常跟随、侧向搜索、后方掉头、转向前进辅助、短时单站连续跟随以及自动启动检查中独立的4米上限。有限数值的远距离定位可继续通过距离检查；实际无线覆盖和定位精度仍取决于硬件及环境，并未实测远距离行走效果。

保留基站最小有效距离0.2米、跟随近距离0.5米停车、目标/底盘新鲜度、绑定ID、数据跳变、前后方向确认、角度、急停和指令看门狗检查。速度策略及最高90%前进比例不变。水平跟随角度仍为±90°，可靠角度配置±60°；俯仰及转向前进辅助的角度门限保持。

配置解析器仍支持有限数值的`max_range_m`，可按需要恢复上限；`null`仅取消最大距离检查，NaN、无穷大和近距离非法值继续拒绝。没有新增狗端备份目录，候选构建和测试文件使用临时目录并在部署后移除。历史最终版标签`final-8771-20261117`保持原样，当前部署以`deployment/UNLIMITED_RANGE_DEPLOYED.json`和`deployment/compose.current.yaml`为准。

验证：236项相关本地测试通过；同样236项测试在无网络候选容器内通过，候选行为冒烟通过。一个既有配置布局用例继续排除，未宣称全部历史测试通过。

## 2026-11-18 常规模式（楼梯）

8771网页增加第三个选择`normal_stairs`，仍共用现有服务及端口。选择通过原有CSRF及状态新鲜度检查，保存到同一个`auto_state/follow_mode.json`；重启后保留。普通人工接管临时让权后继续识别手环，明确停止和急停状态保持。新接口为`POST /api/follow/mode/normal_stairs`。

楼梯选择的目标组合为`Mode=0`、`GaitParam=4099`（`0x1003`）。服务先撤销运动指令并等待静止；如果模式不同，先请求模式并等待新的基础状态反馈，再请求目标步态。已经处于模式0时直接切步态。每个阶段最多等待2秒；没有确认实际模式和步态一致，不允许输出跟随指令。切回普通常规/辅助模式时目标步态恢复`0x1001`。不将未确认的`0x1002`当作楼梯步态。

楼梯模式与普通常规模式共用同一套跟随策略，区别仅为目标步态（0x1003与0x1001）。不增加楼梯专用的30%前进、20%转向、±20°角度门限，也不禁用搜索或掉头。两者使用相同的前进/转向比例、角度检查、短时单站连续跟随、侧向/丢失搜索及后方掉头。发送器最高前进比例和最高转向比例均为90%（归一化比例，非标定速度；实际输出由现有控制逻辑决定）。最大距离门限取消继续保留。近距离、数据超时/跳变、底盘异常、急停和指令看门狗检查继续有效。

本地和隔离候选容器各通过267项相关测试（一个已有布局用例继续排除），网页模式选择、状态文案和CSRF交互及候选行为冒烟通过。部署保留原来保存的模式，没有主动发送楼梯切换或行走指令；这台固件对`0x1003`的实际反馈及上下楼效果仍需现场验证。进入楼梯前完成选择和模式/步态确认。最新部署记录见`deployment/STAIRS_SHARED_DEPLOYED.json`，早期记录保存在`deployment/STAIRS_MODE_DEPLOYED.json`，实际Compose见`deployment/compose.current.yaml`。狗端不新增备份文件。

普通常规与楼梯模式的丢失处理相同：定位数据超过300ms视为过期并撤销正常前进；只有满足最近可靠侧向方向等搜索条件才原地转向，否则零轴等待。搜索控制器的上限为180°或12秒，自动跟随的连续有效目标丢失5秒规则可提前终止搜索并回到等待。重新获得稳定定位后按自动许可恢复跟随，无需网页重新启用。267项相关测试包含相同输入下普通常规/楼梯输出一致、失联搜索、无方向停车及后方掉头对比。
