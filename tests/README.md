# ApexNav 测试入口

2026-12-11前方150°雷达配置验证：543项unit、6个C++程序、16项ROS与1项PTY管道通过。
新增`test_laser_sector`、`test_front150_mapping`、`test_lidar_mapping_node`及相机只找物测试；
复现命令和全部回放（含失败）见[本次记录](../docs/experiments/2026-12-11-tracer-front150.zh-CN.md)。

测试集中在本目录，运行算法留在`vlm/`、`habitat2ros/`和`src/`。项目架构见[设计说明](../docs/OBJECTNAV_DESIGN.zh-CN.md)。

## 分组

| 分组 | 文件数 | 覆盖 | 运行影响 |
| --- | ---: | --- | --- |
| `unit/` | 21 | Qwen严格响应/费用/重试、prompt兼容、对象来源、复查/观测/比较状态、离线审计、批处理与有界恢复、实机有界移动/转向、自由文本目标、相机预览与传感器时空接口 | API使用mock或本机loopback；预算、模拟输出在临时目录；不加载模型或执行导航 |
| `cpp/` | 5 | 主/环带/备用观测几何、观测顺序、排序与候选池、实机轨迹碰撞采样 | 临时编译纯逻辑断言，不替换安装或构建overlay |
| `integration/` | 6 | 真实ROS节点参数/消息、mapper同步回执、Habitat相机动作兼容、实机目标RGB-D/TF、模拟传感器失联、轨迹停止与规划入口 | 要求无活动评测；短时启动规划器并清理，不启动模型或正式导航 |
| `fixtures/` | 1 | legacy/v1的48组提示词哈希 | 兼容基准，不能为让新测试通过而更新旧哈希 |

统一使用`run.py`。加载器仅收集定义在当前模块的TestCase，避免导入的夹具类被再跑一遍；继承用例在不同配置子类上的检查仍保留。默认只运行unit，不会隐式启动ROS。

## 在现有环境运行

主机项目根目录执行，使用既有`apexnav-jazzy-egl`容器：

```bash
docker exec -w /workspace/ApexNav -e PYTHONDONTWRITEBYTECODE=1 \
  apexnav-jazzy-egl /opt/apexnav_venv/bin/python tests/run.py unit

docker exec -w /workspace/ApexNav -e PYTHONDONTWRITEBYTECODE=1 \
  apexnav-jazzy-egl /opt/apexnav_venv/bin/python tests/run.py cpp
```

集成测试需要现有ROS环境和与源码匹配的构建；以下使用移除方向模块后独立重建的overlay。`ROS_DOMAIN_ID=179`隔离测试通信，但仍须确认没有活动评测；入口还会检查容器内相关进程。

```bash
docker exec -w /workspace/ApexNav -e PYTHONDONTWRITEBYTECODE=1 \
  -e ROS_DOMAIN_ID=179 -e ROS_LOG_DIR=/tmp/apexnav-cleanup-ros-tests \
  apexnav-jazzy-egl bash -c \
  'source /opt/ros/jazzy/setup.bash && source outputs/build/semantic-v2-final-20261119/install/setup.bash && /opt/apexnav_venv/bin/python tests/run.py integration'
```

容器内已配置ROS/overlay时可用`python tests/run.py all`依次运行三组，`-v`显示用例。命令应使用该容器的Python虚拟环境；单纯在主机安装Python并不具备Habitat/ROS依赖。

2026-11-18整理后实测：**230项unit、5项integration、5个C++测试程序全部通过**。保留208个显式Python `test_*`方法；运行数量含不同配置子类继承的边界检查，与方法定义数不同。依赖仅出现既有Gym/AMP弃用和插件重复注册提示，没有测试跳过或失败。

2026-11-19移除方向前沿后：**230项unit、4项integration、4个C++测试程序全部通过**，完整六包在`outputs/build/semantic-v2-final-20261119/`独立重建成功。只删除方向模块专用几何/启动测试；原环带、备用观测、候选比较和同步检查保留。当前为23个测试文件、207个显式Python `test_*`方法。没有运行正式导航或付费API。

## 2026-11-18合并与迁移记录

原31个测试文件变为24个；删除旧位置，保留有效断言。没有删除实验原件、冻结控制或运行中的父类。

| 原位置 | 当前归属 |
| --- | --- |
| `vlm/test_qwen_review.py` + `test_qwen_response.py` | `unit/test_qwen_review.py`；响应证据类只复用夹具，不再重复继承整套基础测试 |
| `vlm/test_semantic_prompt.py` + `test_semantic_prompt_v2.py` | `unit/test_semantic_prompt.py`；两种policy仍分别验证 |
| `docker/test_audit_annular.py` + `test_audit_choice.py` + `test_audit_crop_pose.py` | `unit/test_audit.py`；来源、几何、比较与单点边界均保留 |
| `docker/test_choice_launch.py` | `integration/test_planner_launch.py`；方向模块专用启动用例已删除 |
| `docker/test_active_view.cpp` + `test_annular_view.cpp` + `test_crop_pose_view.cpp` | `cpp/test_active_view.cpp`；三个断言组独立函数，由同一main执行 |
| 其他`vlm/test_*.py` | 同名`unit/test_*.py` |
| `docker/test_batch.py`、`test_network_recovery.py`、`test_remote_api.py` | 同名`unit/`文件 |
| `docker/test_observation_barrier.py`、`test_habitat_actions.py` | 同名`integration/`文件 |
| 其余`docker/test_*.cpp`和`docker/tests/test_candidate_choice.cpp` | 同名`cpp/`文件 |
| `vlm/semantic_prompt_compatibility.json` | `fixtures/semantic_prompt_compatibility.json` |

历史实验记录中的旧命令/路径是当时的事实，未批量改写；需要复现对应来源时使用历史提交或源码快照。新结构下不再使用`python -m vlm.test_…`等旧入口。

## 后续维护

2026-12-08纯RGB-D迁移：64项相关unit及7项合成ROS传感器测试通过。
`unit/test_rgbd_navigation.py` 覆盖真实PnP合成运动、杠杆臂、深度尺度/纹理/跳变拒绝、
曝光过期、地图未知/障碍、目标图片绑定、相机线程启停及CAN接收调度；
`integration/test_real_sensors.py` 检查ROS实际发布`rgbd`来源及完整相机位姿。
主机离线命令（不打开设备）：

```bash
OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 -m unittest \
  tests.unit.test_rgbd_navigation tests.unit.test_target_approach \
  tests.unit.test_environment_pose tests.unit.test_action_execution tests.unit.test_action_sensors
```

30帧新安装录像及旧10cm首尾视觉回放见
[纯RGB-D记录](../docs/experiments/2026-12-08-tracer-rgbd-only.zh-CN.md)。旧转圈回放未通过，
不算全房间定位验收。真实设备启动仍须逐次准备确认。

首次纯RGB-D实测后，地面高度分类改用当前深度拟合的地面平面；66项相关unit通过。
新增小倾角/竖直偏差修正与低矮障碍保留，拒绝桌面、墙面、狭窄支撑和缺深度。
79帧真实记录回放的两种扫掠全部通过；未自动启动第二次实测，ROS接口未修改。

机器人移远后的显式1.2m计划上限：69项相关unit通过；默认仍为1m，补充扩展距离
的45秒完成、独立预算/越界拒绝、冻结计划及50cm停车几何测试，无真实运动。

第二次纯RGB-D起步因0.5秒位姿过期停车；批量深度特征计算优化后70项相关unit通过。
新增边缘/空洞/断层/舍入的旧算法逐项等值测试，真实20帧位姿重算完全一致；
离线处理P95从153.8ms降至107.2ms，实际运行发布年龄另行记录，未放宽过期门槛。

2026-12-08盆栽任务动作接口：完整454项unit通过；3项
`integration/test_action_executor.py` 与2项 `integration/test_physical_objectnav.py` 通过。
新执行器测试使用合成CAN/环境位姿，覆盖真实ROS请求、延迟控制模式回执、障碍拒绝、
运动期间停止和环境停稳回执；单元测试另覆盖共享预算、支架限定距离过滤和独立看门狗。
这些结果不等于真实行走或完整找物验收。现场静止结果见
[盆栽检查记录](../docs/experiments/2026-12-08-tracer-plant-approach.zh-CN.md)。

2026-12-08环境位姿迁移、关键帧及小循环修正：完整437项unit通过；`test_environment_pose.py` 覆盖
雷达→底盘杠杆臂、连续yaw/插值、关键帧抑制静止累计漂移、轮轴/车身中心区别、
前进与转圈环境完成条件和全流程故障停车。
`test_laser_registration.py` 另覆盖2–4周期数值终止、严格重复、全部状态跨度和原几何拒绝。
`test_real_sensors.py` 的4项合成ROS集成通过；`test_urg_capture.py` 的9项伪终端
集成通过（设置既有 `URG_SDK_PREFIX`），包括600帧有界流与激光关闭验证。均不启动真实设备。
第三次转圈后修正曝光等待期间不断替换最新图像的问题；ROS传感器集成增至6项并通过，
覆盖图像领先环境位姿时保留原帧等待、等待曝光过期停止；另有33项相关unit通过。

2026-12-07自由文本目标迁移新增 `unit/test_real_world_target.py` 与
`integration/test_real_world_target_node.py`。前者检查中文/英文目标、完整描述核验、
无证据不接受、投影与去畸变；后者通过合成RGB-D/TF和mock模型检查实际ROS节点，
以及实机规划入口、不同分辨率和无效深度清理。保留原48组仿真prompt哈希。
集成测试改用本次源码构建的独立overlay：

```bash
docker exec -w /workspace/ApexNav -e PYTHONDONTWRITEBYTECODE=1 \
  -e ROS_DOMAIN_ID=187 -e ROS_LOG_DIR=/tmp/apexnav-target-ros-tests \
  apexnav-jazzy-egl bash -c \
  'source /opt/ros/jazzy/setup.bash && source outputs/build/tracer-target-20261207/install/setup.bash && /opt/apexnav_venv/bin/python tests/run.py integration'
```

不启动真实相机、底盘控制节点或付费API。不要把该测试命令替换为真实感知的`--run`。
该版本实测：**271项unit、6项integration、4个C++程序通过**，六包独立构建成功。

Tracer Mini 接口与有界移动脚本的离线测试可直接在主机运行：

```bash
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest tests.unit.test_tracer_move_10cm -v
```

这些测试模拟 CAN 与时间，不连接底盘、不配置系统服务、不调用 sudo。

- 新Python测试放相应分组、命名`test_*.py`；新纯C++断言放`cpp/test_*.cpp`。不要把正式评测或付费Qwen请求放进unit。
- 夹具可复用；不为缩减文件数删除仍被最终版继承的功能检查。不同阶段policy/开关是兼容合同，应保留正反例。
- 如新增了公共测试支持函数，再提取到独立helper；当前以少量夹具导入复用，不为每个历史版本增加新运行入口。
- C++逻辑改动后既要测试，也要重新构建独立overlay，不能仅因旧二进制集成测试通过就认为新源码已验证。
- 仓库源码摘要会统计测试文件，路径迁移也会改变摘要；本次整理不改变历史provenance，不允许恢复旧冻结控制器。

`unit/test_rgbd_viewer.py` 用合成图像和临时本机 HTTP 端口检查成对快照、过期/错误帧拒绝、停止令牌、页面目标转义和缺驱动错误反馈；不打开真实相机或 CAN，也不发送外部请求。可与运动检查一同运行：

```bash
PYTHONDONTWRITEBYTECODE=1 python -m unittest tests.unit.test_rgbd_viewer tests.unit.test_tracer_move_10cm -v
```

2026-12-07 传感器接入新增 `unit/test_real_sensors.py` 和
`integration/test_real_sensors.py`：检查相机采集时间、外参、轮距回绕/跳变、只读
CAN 过滤与 netlink 查询；合成 HTTP/CAN 驱动实际 ROS 节点，验证地图深度与位姿
严格同戳、无运动输出、相机重启/CAN 失联终止、启动失败留证。
目标节点集成用例另检查外部建图模式不创建重复发布器，以及点云保留深度时间。
本轮 **287 项 unit、11 项 integration 通过**；未改 C++，复用已验证 overlay。

随后按 Tracer Mini 用户手册加入物理参数与轨迹停止修复。新增
`integration/test_physical_trajectory_stop.py`，用合成里程计检查实际 C++ 节点的
停止锁定、转向/轨迹取消、失联与旧消息拒绝、异常指令、初始化转圈取消和 MPC 限速。
速度只发布到 `/test/stop/velocity`，不启动 CAN；新增的连续 FSM 结束测试也只使用
合成触发与空地图。此后集成测试需使用新 overlay：

```bash
docker exec -w /workspace/ApexNav -e PYTHONDONTWRITEBYTECODE=1 \
  -e ROS_DOMAIN_ID=192 -e ROS_LOG_DIR=/tmp/apexnav-stop-tests \
  apexnav-jazzy-egl bash -c \
  'source /opt/ros/jazzy/setup.bash && source outputs/build/tracer-stop-20261207/install/setup.bash && /opt/apexnav_venv/bin/python tests/run.py integration'
```

新 overlay 仅构建 trajectory_manager、exploration_manager，依赖保留的
`tracer-target-20261207` 四个包；不能删掉下层安装后只保留新目录。
本轮20项整套集成及4个C++程序通过；最终执行器小修重建后，9项执行器和新增1项FSM结束
用例再次通过，当前集成共21项。单元逻辑未再改动，保留前述287项通过记录。

新增 `unit/test_tracer_turn_10deg.py`：18项离线检查覆盖角速度大端帧、分别限制前进/转向的发送边界、
角速度积分与轮里程一致性、反向/停滞/反馈失联/循环延迟、累计行程与命令角度预算、取消、
异常控制模式、默认不开CAN、停车失败不报成功。与旧前进测试合计45项，可在主机运行：

```bash
PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 -m unittest \
  tests.unit.test_tracer_turn_10deg tests.unit.test_tracer_move_10cm -v
```

本轮整套 **305项unit通过**；没有改C++或ROS消息接口，未重跑不相关集成/正式评测。
首次全套发现预览停止用例在HTTP响应后立即读取事件的线程竞争；改为最多等待0.5s的停止事件，
没有放宽相机新鲜度或硬件保护阈值。以上测试不打开真实相机、不发送真实CAN、不调用付费API。

首次实测发现0x311实际通道顺序与手册默认相反后，新增4项显式轮序测试：观测值回归、
非法/自动顺序拒绝、匹配顺序正常动作、交换顺序后反向/失联/停车异常仍失败。
转向22项+原前进27项，共49项相关测试通过；其余逻辑未改，未重复整套或ROS集成。

实机搜寻准备修复了连续规划器距原点1.5m内跳过障碍检查的问题。新增
`cpp/test_trajectory_safety.cpp`，检查原点平移不改变碰撞判断、近处障碍、窗口末端、
未知区域和无效输入；5个C++程序通过。仅重建exploration_manager到
`outputs/build/tracer-search-20261207/install/`，继承`tracer-stop-20261207`下层依赖，
实际新二进制的4项`tests.integration.test_real_world_target_node`通过。
这组测试使用合成传感器与mock模型，不连接设备、不开执行器、不调用云端。

冻结实景点到点规划发现失败后仍发布空轨迹，新增
`test_physical_point_goal_failure_stops_without_empty_or_stale_trajectory`：
空地图导致规划失败，以及非有限目标、错误坐标系、非法四元数均应停车且不发布轨迹。
旧二进制已重现缺陷；新`tracer-point-20261207`独立overlay的5项目标节点/地图集成通过，
同一冻结实景回放也只收到停车。该回放未找到路线，不能据测试通过声称导航可用。

`unit/test_tracer_scan.py`最初新增8项受限一圈扫描检查，模拟时间/CAN验证全程限额、
设备与地图失联、取消、停滞、反向、停车失败和默认不打开设备；与转向/前进共57项通过。
`integration/test_scan_mapping.py`使用合成ROS传感器和实际mapper，验证健康文件、
同戳深度/位姿记录与意外速度发布器拒绝；1项测试含2场景通过，不打开相机或CAN。
使用`tracer-point-20261207` overlay，可分别运行：

```bash
PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 -m unittest tests.unit.test_tracer_scan tests.unit.test_tracer_turn_10deg tests.unit.test_tracer_move_10cm -v
# 容器内，先source Jazzy和tracer-point overlay，使用独立ROS_DOMAIN_ID：
/opt/apexnav_venv/bin/python -m unittest tests.integration.test_scan_mapping -v
```

底盘朝向优先改动另加3项扫描测试（60°预算、约11%轮角差仍按底盘角停车、
大差异仍终止）和3项时间对齐测试（异步角速度积分、禁止外推、缺帧/回退）。
扫描、原10°/10cm及真实传感器单元测试共73项通过；传感器与扫描地图的ROS合成
集成共5项通过。旧001的离线CAN回放也核对了原生角速度积分，不启动真实设备。

`unit/test_urg_identify.py`包含10项纯离线协议测试，覆盖Hokuyo信息查询校验和、
状态/echo错误、设备序列号脱敏、禁止测距/激光/转速/复位命令，以及默认不开设备。
另覆盖已处于SCIP2的设备拒绝模式切换时继续信息查询的兼容处理；仅切换命令可接受
校验正确且无额外数据的`0E`，VV/PP/II的错误及坏校验和仍拒绝。
厂商固定VV/PP/II报文验证信息行分号不参与校验，状态行保持普通算法；另覆盖错误
包含命令和行号但不泄露序列号、分段接收及错误分隔符/校验码拒绝。
这不代表实际雷达型号或测距已经通过检查。

`integration/test_urg_capture.py`含7项真实urg_c驱动+PTY雷达模拟测试，不连接真实设备。
设置`URG_SDK_PREFIX`为本机解包C库前缀后运行，未设置时明确skip。
覆盖50帧与设备tick回绕、坏校验、超时/重复tick、停止验证失败、错误参数、取消和默认离线；
构建与命令见[雷达接入说明](../real_world_test_example/URG.zh-CN.md)。

`unit/test_record_static_sensors.py`含11项静止联合记录离线测试：完整管道及清理、
tick回绕、扫描与停止确认完整性、旧/异常时间、无效距离保留、RGB/深度区间重叠、
默认不开设备、root/非管道拒绝、CAN启动失败、管道阻塞时限、相机退出/启动过迟。
硬件与时钟均模拟，不打开相机/CAN/雷达；运行：

```bash
PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 -m unittest tests.unit.test_record_static_sensors tests.unit.test_real_sensors -v
```

`unit/test_urg_access_setup.py`含7项离线测试，覆盖精确USB端口/账号匹配、规则文本注入拒绝、
sudo原用户识别、冲突或不安全文件保留、仅目标tty触发、应用后校验及默认只读。
全程模拟udev和权限，不写系统规则，不打开串口：

```bash
PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 -m unittest tests.unit.test_urg_access_setup -v
```

`unit/test_laser_registration.py`和`unit/test_laser_tracking.py`共18项离线测试：
x/y/yaw方向、传感器杠杆位移、噪声/离群点、单墙/平行走廊退化、无重叠、非法初值、
无效射线/断面不跨接，以及过期/未来/重复/漏帧、tick回绕、队列异常、失败后锁定无效、
报告不覆盖原始数据、失败回放保留前缀。只用合成几何/时钟，不访问真实设备。

```bash
OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 -m unittest tests.unit.test_laser_registration tests.unit.test_laser_tracking -v
```

实时静止定位检查另新增5项：分段JSONL完整接收/关闭、配准耗时计入新鲜度、等帧期间
主动过期、部分或失败关闭拒绝、记录器遇到陈旧管道后清理相机。上述定位测试现22项，
连同12项静止记录测试共34项通过；加入`tests.unit.test_record_static_sensors`运行全组。

`unit/test_tracer_laser_turn.py`11项与`unit/test_probe_sensors.py`7项验证新观测闭环测试：
雷达比CAN转角更大时按观测停车、杠杆平移保留、相机/雷达故障、取消/延迟/超时、
无进展、CAN故障和停车失败、完整关闭、过期位姿、固定二进制摘要和仅自有进程组清理。
数值循环修正新增4项定位测试：不均匀带噪表面恢复已知运动、默认方法保持、
小循环的重复/跨度界限、退化/无重叠拒绝和选项不绕过失效锁定；定位测试现26项。
5°短转检查仍使用原有速度/时限/指令预算。合并静止记录及旧10°/10cm检查共105项通过：

```bash
OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 -m unittest tests.unit.test_probe_sensors tests.unit.test_tracer_laser_turn tests.unit.test_laser_registration tests.unit.test_laser_tracking tests.unit.test_record_static_sensors tests.unit.test_tracer_turn_10deg tests.unit.test_tracer_move_10cm -q
```

`integration/test_probe_sensors.py`另有2项真实urg_c+PTY+管道+实时线程测试，
输入合成房间/退化圆形扫描，启用小循环选项并验证失败后仍关闭激光，均不连接
真实相机/CAN/雷达；原7项驱动集成保持，无驱动源码改动。
设置前文`URG_SDK_PREFIX`后运行；实际时钟的200ms新鲜度门槛保持，受调度延迟影响时
测试应失败并保留诊断，不能增大时限来宣布实时通过。

`unit/test_runtime_device.py`4项检查本机DINO/SAM显式CPU设备参数、所有权记录、
已运行设备不符拒绝、默认行为保留和其他模型不误用该选项，不加载模型或访问CUDA：

```bash
PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 -m unittest tests.unit.test_runtime_device -q
```

真实CPU HTTP推理另用已保存阳性图完成DINO/SAM验证，见
[模型恢复记录](../docs/experiments/2026-12-08-local-model-cpu-recovery.zh-CN.md)；不算新实机采集。

## 2026-12-08 共享实机 ObjectNav

`unit/test_physical_objectnav.py` 检查完整复查继承链对真实RGB-D/定位的适配、
400步后观测、Top5、两次类别调用、相似类别/门槛、环境定位时效和动作回执。
`cpp/test_camera_heading.cpp` 检查实际光学Z轴的地图朝向及仿真旧行为。
`integration/test_physical_objectnav.py` 检查新入口与真实C++初始观测/关联，
以及模拟规划/执行回执下的初审—观测—动作—联合核验全过程。
模型均mock，不打开真实设备或调用外网API。

最终验证：**415项unit、6个C++程序、9项相关ROS集成测试通过**。
其中新增实机适配器15项unit、2项ROS；保留旧六类prompt哈希与400步仿真边界测试。
独立构建 `plan_env` 与 `exploration_manager` 到 `tracer-review-20261208`，
仍依赖此前 tracer-point/stop/target overlays。复现集成测试（容器内）：

```bash
source /opt/ros/jazzy/setup.bash
source outputs/build/tracer-review-20261208/install/setup.bash
ROS_DOMAIN_ID=197 ROS_LOG_DIR=/tmp/apexnav-shared-tests \
  /opt/apexnav_venv/bin/python -m unittest \
  tests.integration.test_physical_objectnav \
  tests.integration.test_planner_launch \
  tests.integration.test_observation_barrier \
  tests.integration.test_real_world_target_node
```

只在无活动评测/实机实验时执行。测试通过不代表环境定位/CAN动作后端已经对接，
也不代表完成了现实导航验收；接口边界见 [共享入口说明](../real_world_test_example/OBJECTNAV_SHARED.zh-CN.md)。

单源雷达模式新增 `unit/test_laser_plane.py`、`unit/test_target_approach.py`：二维射线、
初始空地声明被障碍覆盖、失效/遮挡不清空、停车、已知目标与传感器杠杆对齐、
角速度增益误差下的雷达闭环、无进展/走偏和故障停止。配准测试覆盖仅数值耗尽回退、
默认保持、几何/双向失败不可绕过；`test_action_sensors`检查没有相机依赖及支架外廓。
均不打开真实硬件；真实采集必须另获本轮准备确认。
本次完整单元505项、雷达管道2项、ROS执行器3项通过；完整单元命令须含 `PYTHONPATH=.:docker`。

600帧启动修复另在 `test_probe_sensors` / `test_target_approach` 覆盖默认二进制选择、
构建清单缺失/哈希变化时禁止硬件访问；雷达PTY管道新增默认600帧全程及QT/IDLE检查，
约60秒，不连接真实雷达或底盘。相关单元与PTY可一起运行：

```bash
URG_SDK_PREFIX="$PWD/experiment_notes/tracer-mini-bringup-20261207/urg-sdk/root/opt/ros/humble" \
OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. /usr/bin/python3 -m unittest \
  tests.unit.test_probe_sensors tests.unit.test_target_approach tests.integration.test_probe_sensors -v
```

后续支架/低速参考帧修复：`test_action_sensors` 覆盖显式后方400mm/侧方300mm
过滤、边界外及前方回波保留、外廓扩大；`test_laser_tracking` 覆盖仅在成功匹配后
每10帧更新参考，默认行为与失败锁止保留。600帧PTY测试同步验证此配置的整条发布链。

## 实机录像与地图归档

`unit/test_recording_export.py`验证原始深度/时间戳保留、缺帧显示、混合相机会话拒绝、
三态栅格/原点/Y轴方向、地图重启拒绝、输出不覆盖及中断前缀保存：

```bash
OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=.:docker /usr/bin/python3 -m unittest \
  tests.unit.test_recording_export tests.unit.test_physical_objectnav tests.unit.test_laser_sector -q
```

`integration/test_front150_mapping.py`另检查实际C++缓冲区到ROS行主序栅格的导出、
前视空闲/侧面未知/末行边界，以及实际地图NPZ/PGM落盘。容器中source
`outputs/build/tracer-recording-20261211/install/setup.bash`后，在隔离ROS域运行：

```bash
ROS_DOMAIN_ID=197 ROS_LOG_DIR=/tmp/apexnav-map-recording-tests OPENBLAS_NUM_THREADS=1 \
  /opt/apexnav_venv/bin/python -m unittest \
  tests.integration.test_front150_mapping tests.integration.test_physical_objectnav -v
```

上述均不连接设备或云端。实际视频另用FFmpeg完整解码验证，原始数据留在忽略目录。

2026-12-11完整实机入口：`unit/test_navigation_session.py`覆盖显式长任务预算、默认无设备、
同一bind mount与子进程失败；`integration/test_physical_objectnav.py`新增真实C++首动作
是水平转向的检查；`test_urg_capture.py`新增9000帧与取消时QT/OFF/IDLE检查。
仍使用合成输入，不因测试启动真实设备。整轮入口见
[导航说明](../real_world_test_example/NAVIGATION_SESSION.zh-CN.md)。

首次整轮转向后相机帧时间检查退出：新增导航相机短暂坏帧丢弃/恢复与持续缺帧停止，
`test_probe_sensors`和`test_real_sensors`相关28项unit、10项合成ROS通过；不代表新的现场验收。

2026-12-11连续共享ObjectNav：整轮默认`--control-mode continuous`，旧离散模式保留。
92项相关unit、15项ROS集成及6个C++检查通过；实际重建到
`outputs/build/tracer-continuous-20261211/install/setup.bash`。
新增`test_continuous_control`与`test_continuous_navigation`，另扩展共享语义集成测试，
覆盖持续转圈/前进、重规划无零速、曝光位姿与当前雷达位姿分离、慢推理心跳、
复查/主动观测链及失联/障碍/ROS停止。均使用合成数据，不打开真实CAN或传感器。

```bash
OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 -m unittest \
  tests.unit.test_continuous_control tests.unit.test_navigation_session -v
# 容器内source新overlay，确认无实机/评测进程后，在独立ROS_DOMAIN_ID运行：
/opt/apexnav_venv/bin/python -m unittest \
  tests.integration.test_continuous_navigation tests.integration.test_physical_objectnav -v
```

连续模式余量/恢复更新：97项相关unit、17项ROS集成检查通过；C++与消息重建至
`outputs/build/tracer-continuous-clearance-20261211/install/setup.bash`。
`test_continuous_clearance`检查减速区、完整外廓停车、未知/过期数据拒绝；
`test_continuous_control`新增反向全景与静止抖动记账；`test_continuous_navigation`
新增短暂阻挡恢复、10秒持续阻挡结束、实际C++反向全景及暂停恢复检查。
以上使用合成CAN/雷达，另以已保存实测数据离线回放，不启动新实机实验。

2026-12-17前150°导航参考帧修正：99项相关unit、3项PTY驱动/采集集成检查通过。
`test_laser_tracking`覆盖一次相邻参考替换、相同质量门槛、替代失败锁止以及旧档位、
过期或其他几何失败不重试；`test_probe_sensors`覆盖首次故障不被退出错误覆盖。
另回放本轮317帧和上一轮327帧原始扫描；不通过此检查启动真实传感器或底盘。

2026-12-17连续导航002数据交接：位姿/扫描单次原子发布；仅导航档按序消化≤750ms处理积压，
控制位姿200ms与碰撞扫描250ms保持，积压时发零速，连续等待≤1秒。
`test_laser_tracking`与`test_environment_pose`覆盖旧数据不成为新鲜位姿、恢复、超限锁止和身份/时钟拒绝；
`test_action_execution`覆盖等待总时限；`test_laser_sector`检查地图读取同一快照。
`test_probe_sensors`集成用真实C驱动+PTY检查兼容文件与位姿历史同代；
`test_continuous_navigation`新增短暂积压零速恢复和持续失联退出，
`test_lidar_mapping_node`新增发布暂停后恢复、真实数据中断仍退出；全为合成输入，无真实设备。
实测记录与526帧离线注入回放见`docs/experiments/2026-12-17-tracer-laser-transport.zh-CN.md`。

2026-12-17连续导航003近障修正：仅连续导航宽松档采用2cm低速额外余量，
PATH/FACE短弧受阻时可选一次经检查的另一圆弧；保留安装外廓、未知障碍、限速与预算。
105项相关unit和10项ROS集成通过；新增完整转向后前进、跨重规划保留方向、双向受阻与HOLD取消检查。

```bash
OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=.:docker /usr/bin/python3 -m unittest \
  tests.unit.test_continuous_control tests.unit.test_continuous_clearance \
  tests.unit.test_navigation_session tests.unit.test_action_execution tests.unit.test_action_sensors \
  tests.unit.test_environment_pose tests.unit.test_laser_sector tests.unit.test_physical_objectnav -q
# 容器内source tracer-continuous-clearance-20261211 overlay后，隔离ROS域、合成CAN/雷达：
ROS_DOMAIN_ID=196 /opt/apexnav_venv/bin/python -m unittest tests.integration.test_continuous_navigation -v
```

873帧真实记录的离线几何回放见`docs/experiments/2026-12-17-tracer-turn-clearance.zh-CN.md`。
以上不启动真实底盘，不将通过测试等同于完成目标导航。

2026-12-17 连续导航 004 的 [CAN 启动与停车核验](../docs/experiments/2026-12-17-tracer-can-startup.zh-CN.md)
通过 120 项单元和 20 项 ROS 集成测试。以下测试只使用合成设备与模型替身。

```bash
OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=.:docker /usr/bin/python3 -m unittest \
  tests.unit.test_tracer_move_10cm tests.unit.test_tracer_turn_10deg tests.unit.test_action_execution \
  tests.unit.test_continuous_control tests.unit.test_continuous_clearance tests.unit.test_navigation_session \
  tests.unit.test_physical_objectnav tests.unit.test_action_sensors -q
# 容器内加载 ROS Jazzy 及 tracer-continuous-clearance-20261211 overlay，使用独立域
ROS_DOMAIN_ID=196 /opt/apexnav_venv/bin/python -m unittest tests.integration.test_continuous_navigation \
  tests.integration.test_physical_objectnav tests.integration.test_action_executor -v
```

2026-12-17 [连续导航 005](../docs/experiments/2026-12-17-tracer-plant-priority.zh-CN.md)
的稀疏配准与可达目标优先通过 129 项单元和 9 项 ROS 集成测试。新构建仅编译
`exploration_manager`，继承 `tracer-continuous-clearance-20261211`。使用合成传感器和模拟核验。

```bash
OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=.:docker /usr/bin/python3 -m unittest \
  tests.unit.test_laser_sector tests.unit.test_laser_tracking tests.unit.test_laser_registration \
  tests.unit.test_environment_pose tests.unit.test_probe_sensors tests.unit.test_navigation_session \
  tests.unit.test_continuous_control tests.unit.test_physical_objectnav tests.unit.test_continuous_clearance -q
# 容器内加载 ROS Jazzy 及 tracer-plant-priority-20261217 overlay，使用独立域
ROS_DOMAIN_ID=196 /opt/apexnav_venv/bin/python -m unittest \
  tests.integration.test_continuous_navigation.ContinuousNavigationROS.test_visible_confirmed_reachable_object_takes_priority_over_panorama \
  tests.integration.test_continuous_navigation.ContinuousNavigationROS.test_real_shared_fsm_accepts_moving_observation_without_rewinding_laser_pose \
  tests.integration.test_physical_objectnav tests.integration.test_lidar_mapping_node -v
```

2026-12-17 [雷达主定位、视觉增量辅助及独立深度地图](../docs/experiments/2026-12-17-tracer-rgbd-assist.zh-CN.md)。
在容器内加载 Jazzy 与 `outputs/build/tracer-rgbd-assist-20261217/install/setup.bash` 后运行。
集成测试使用隔离域和合成输入，无需真实设备。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2 PYTHONDONTWRITEBYTECODE=1
/opt/apexnav_venv/bin/python tests/run.py unit
ROS_DOMAIN_ID=196 /opt/apexnav_venv/bin/python -m unittest \
  tests.integration.test_rgbd_mapping \
  tests.integration.test_real_sensors.TestRealSensors.test_camera_map_publishes_depth_and_pose_but_no_odometry \
  tests.integration.test_front150_mapping tests.integration.test_continuous_navigation \
  tests.integration.test_lidar_mapping_node tests.integration.test_physical_objectnav \
  tests.integration.test_real_sensors.TestRealSensors.test_camera_only_has_no_occupancy_odometry_or_localization_publisher \
  tests.integration.test_observation_barrier -v
```

2026-12-17 [连续导航关键帧与转向调整](../docs/experiments/2026-12-17-tracer-smooth-navigation.zh-CN.md)。
将上方测试的 overlay 改为 `outputs/build/tracer-smooth-navigation-20261217/install/setup.bash`，
使用相同的单元与 ROS 集成命令，并运行 `/opt/apexnav_venv/bin/python tests/run.py cpp`。
新增稀疏关键帧周期、路线有效性、目标撤换、暂停恢复、直角弯和模拟 CAN 转向测试。
原版对照用 `--navigation-style classic`，平滑版用 `--navigation-style smooth`。
