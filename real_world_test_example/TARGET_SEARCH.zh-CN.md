# Tracer Mini：指定目标与实机感知接口

**2026-12-08 更新：完整共享复查逻辑使用 [实机共享 ObjectNav](OBJECTNAV_SHARED.zh-CN.md)。**
新入口复用仿真最终版的条件初审、Top5、主动观测、备用短弧和候选比较，取消实机400步截止。
本文以下保留旧 `target_node.py` / 连续 FSM 的历史兼容说明；“逐帧前三候选核验”和固定0.5
是旧入口行为，不适用于新共享入口。新入口与旧入口不得同时启动。

本入口接受单名词或详细描述，不限于 Habitat 的六类目标。实机规划使用连续状态机；不会在第 350/400/500 步转入“选分数最高的候选并靠近”的阶段。仿真默认策略和已验收结果保持原样。

调整相机时可使用[本机实时 RGB-D 预览](RGBD_PREVIEW.zh-CN.md)。2026-12-07 已完成“桌子上的书包”的静止检测/完整描述核验，以及 10 cm RGB-D/轮里程联合测试，见[实验记录](../docs/experiments/2026-12-07-rgbd-backpack-validation.zh-CN.md)；尚未验收整轮自主找物。

真实 D435i 与 CAN 已可通过[ROS2 传感器节点](SENSORS.zh-CN.md)接入，并通过静止地图检查；该节点的局部轮里程不是 SLAM。与它并行使用本感知入口时添加 `--external-map-publisher`，由独立传感器进程持续发布地图深度/位姿，模型等待不再阻塞这一数据源。

相机重新固定后，已用物理配置完成[新一次静止书包与障碍地图检查](../docs/experiments/2026-12-07-tracer-target-search.zh-CN.md)：
本机候选约在前方2.60m、右侧0.44m，前方凳子已进入障碍地图，CAN无发送。
本次新图片已获单独授权并通过完整描述核验；绕行执行尚未完成。冻结实景检查发现起点
车身后角仍在未知区域，连续规划失败，已修复失败时仍发布空轨迹的问题。
近原点障碍免检已删除，最新实机规划构建为`outputs/build/tracer-point-20261207/install/`，
仍需保留其下层`tracer-search`、`tracer-stop`和`tracer-target`依赖。

## 输入目标

在项目根目录执行。默认只检查并显示输入，不启动 ROS、模型或底盘：

```bash
python3 -m real_world_test_example.target_node --target '椅子'
python3 -m real_world_test_example.target_node --target '靠窗的红色椅子，带黑色扶手'
python3 -m real_world_test_example.target_node --target 'a blue mug on the wooden desk'
```

`--target` 是本次任务的完整目标，支持中文、英文，长度 1–512 字符。

- GroundingDINO 用简短英文词组提议候选，例如 `red chair`。
- 原始完整描述始终传给 Qwen；物体类别、颜色、材质及位置关系都参与核验。输入单名词时只要求该名词对应的物体。
- 每个候选提供物体裁剪图与标出该物体的场景图，避免把背景中另一个符合描述的物体当作当前候选。
- 只有 `confirmed + adequate` 的结果进入目标点云；属性不符被拒绝、无法观察的位置关系保持不确定。高分不替代确认，运行时间也不会降低门槛。
- 每帧最多核验 3 个检测候选；这个计算上限不等于“找不到就接受前三名”。

默认由同一个 Qwen 模型将目标转换成检测词组；可用 `--detector-text 'red chair'` 直接指定词组、省去启动时的文字转换。该选项不会覆盖 `--target` 的完整核验条件。检测词组是简短英文名词短语，不接受中文或多条句子。

## 启动感知

在既有 Jazzy 容器环境中运行，并 source 与源码匹配的 overlay：

```bash
source /opt/ros/jazzy/setup.bash
source outputs/build/tracer-stop-20261207/install/setup.bash

/opt/apexnav_venv/bin/python -m real_world_test_example.target_node \
  --target '靠窗的红色椅子，带黑色扶手' \
  --detector-text 'red chair with black armrests' \
  --budget-cny 1 \
  --output outputs/real_world/red-chair-001 \
  --run
```

该命令启动感知，不启动底盘驱动、轨迹执行器或探索触发器。`--output` 必须是新目录，保存 `target.json`、逐帧候选审计和独立费用账本；每次换目标须停止本次任务，重启 mapper/planner 后使用新目录。任务 token 防止旧目标点云混入另一任务。

运行前需要已有的 GroundingDINO、MobileSAM、BLIP2 HTTP 服务及 Qwen 凭据。复用 `vlm/server_wrapper.py` 的 `APEXNAV_GDINO_URL`、`APEXNAV_SAM_URL`、`APEXNAV_BLIP2_URL` 配置，默认连接本机端口 12181/12183/12182；Qwen 仍使用现有 `qwen3-vl-plus` 与费用/重试/脱敏逻辑，不更换模型。`--run` 会真实调用这些服务；默认 Qwen 总预算为 1 元，可通过参数设置为大于 0 且不超过 20 元。

相机 ROS 驱动必须发布配准到彩色图像的深度和对应 `CameraInfo`，并提供曝光时刻从相机光学坐标系到 `world` 的 TF。相机离地约 1 m 及“朝前”不足以代替外参标定。节点不写死高度，不套用 Habitat 坐标变换。

| 方向 | 默认接口 | 约定 |
| --- | --- | --- |
| 输入 | `/camera/camera/color/image_raw` | 彩色图像，内部转换为 RGB8 |
| 输入 | `/camera/camera/aligned_depth_to_color/image_raw` | `16UC1` 毫米或 `32FC1` 米；与彩色同分辨率、同光学 frame |
| 输入 | `/camera/camera/color/camera_info` | 当前分辨率的内参和畸变参数，不接受未处理的 binning/偏移 ROI |
| 输入 | TF：`world` → 彩色光学 frame | 包含实时定位和标定外参，取图像时间戳 |
| 输出 | `/detector/clouds_with_scores` | 通过完整描述核验的世界坐标点云；目标 label 为 0 |
| 输出 | `/detector/confidence_threshold` | 固定 0.5，不随帧数降低 |
| 输出 | `/blip2/cosine_score` | 检测词组对应的探索语义分数；不能据此宣布找到目标 |
| 输出 | `/real_world/sensor_pose` | 深度采集时刻的相机光学位姿；外部建图模式不发布 |
| 输出 | `/real_world/normalized_depth` | 去畸变的 uint16 深度，0 无效、65535 对应 4.99 m；外部建图模式不发布 |
| 输出 | `/real_world/target_status` | 完整目标、检测词组、任务 token、状态/错误 |

输入话题可用 `--rgb-topic`、`--depth-topic`、`--info-topic` 覆盖。若单独使用感知，可通过 `--world-frame` 改变目标坐标系；下方规划 launch 固定使用 `world`，两者必须一致。

RGB/深度配对容差为 40 ms，处理前两者年龄均不得超过 0.5 s；模型结果超过 30 s 则丢弃。原始图像和深度采用同一去畸变映射，使用实际内参投影。有效深度范围为 0.15–4.9 m；无效像素保留为未知，实机 mapper 不把 0 深度当成相机位置的障碍物。点云使用深度采集时的位姿，并另记 RGB 时间，不能用模型返回时的新位姿替换。

服务错误、预算不足或结果格式错误会停止感知定时器，发布错误状态和 `/traj_server/stop`；不退回到仅按类别/分数接受目标。相机和定位的持续故障联锁仍须在正式控制集成中处理，不能把本感知节点当成完整底盘看门狗。

## 对接规划器

新增 `target_search_planner.launch.py` 固定 `is_real_world=true`，连接上述实机深度和位姿输出，要求显式提供定位话题与实测内参：

```bash
# FX/FY/CX/CY 分别取当前彩色 CameraInfo.k 的 [0]/[4]/[2]/[5]。
ros2 launch exploration_manager target_search_planner.launch.py \
  odom_topic:=/localization/odom \
  fx:="$FX" fy:="$FY" cx:="$CX" cy:="$CY"
```

这里的 `/localization/odom` 是接口示例，须替换为实际的 `world` 坐标系机器人定位输出；不能拿相机位姿冒充底盘位姿。此 launch 只启动规划器与 TSP 服务，等待既有触发接口，不启动轨迹执行器/CAN 节点。若已有其他执行器订阅 `/planning/trajectory`，仍应按完整控制链理解其作用。

实机 launch 默认加载 `exploration_manager/config/tracer_mini.yaml`：裸底盘尺寸来自用户手册，
初始规划限速 0.03 m/s，膨胀 0.35 m，高度过滤 0.03–1.1 m。可通过
`platform_parameters:=/绝对路径/安装后整机参数.yaml` 覆盖；笔记本/支架外伸需扩大外廓。
这是待实机地图复核的初始配置，不是已完成避障验证。普通 `algorithm_traj.launch.py`
不传平台文件时仍使用原参数，仿真默认不套用 Tracer Mini 外廓。

## 轨迹输出与停止

`tracer_trajectory.launch.py` 是单独的实机轨迹输出入口，默认输出到
`/tracer/requested_velocity`，不是已接通 CAN 的整机启动命令。它要求新鲜的
`world`/`base_link` 里程计，关闭自动初始化转圈，限制 0.03 m/s、0.1 rad/s。
普通旧 `exploration_traj.launch.py` 不提供本次实机保护配置，不应作为实机入口。

实机模式的停止、里程计失联/无效和转向超时会清空轨迹与转向任务、持续发布零速并锁定，
必须重启任务进程后才能接收新运动；恢复里程计或迟到命令不会自行解除。
连续 FSM 结束时也发布 `/traj_server/stop`。这些机制已用合成 ROS 消息验证，
但 ROS 零速输出不等于电机已经停稳：仍需独立有界 CAN 执行器、命令/反馈失联保护和实机停车验收。

接入连续速度前，先用 `tracer_turn_10deg.py` 的独立有界动作核对转向协议：
最高0.1rad/s、约10°、运动阶段最多4s，双反馈估计及停车检查，见
[底盘说明](TRACER_MINI.zh-CN.md#单次小角度转向验证)。默认离线，实测前须本次现场准备确认。
该程序不订阅 `/tracer/requested_velocity`，不构成完整ROS→CAN导航执行器。

新 overlay `outputs/build/tracer-stop-20261207/install/` 构建了 trajectory_manager 与
exploration_manager，依赖原 `tracer-target-20261207` 的另外四包，二者均需保留。

**当前实现范围**：完成自由文本目标、真实 RGB-D 适配、连续规划入口及禁用按步数兜底。连续 FSM 尚未移植仿真最终版完整的 C2 Top5/环带主动复查链；此接口在感知阶段执行完整描述核验。定位、外参、地图高度过滤、相机视场和底盘控制闭环仍需实测配置。当前感知同步调用模型，吞吐受服务延迟影响，尚未验收为实时动态避障链。

旧 `real_world_test_habitat.py` 和原 README 下方示例仍用于 Habitat。不要给它发布详细描述后当作实机入口，也不要把本次接口测试当作自主找物成功率实验。

## 验证与源码

- 文本协议与提示词：`vlm/real_world_target.py`、`vlm/qwen_review.py` 的显式 `target_mode='description'`。
- 候选核验、分割、几何：`real_world_test_example/target_perception.py`。
- ROS 输入与输出：`real_world_test_example/target_node.py`。
- 实机时间步隔离：`ObjectMap2D::setLateReviewEligibility()`；仿真保持原判断。
- 测试入口和命令见 [tests/README.md](../tests/README.md)，本次记录见 [目标输入迁移验证](../docs/experiments/2026-12-07-real-world-target-input.zh-CN.md)。
