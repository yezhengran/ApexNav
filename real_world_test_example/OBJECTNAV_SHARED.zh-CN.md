# 实机共享 ObjectNav 状态机

2026-12-11传感器配置更新见[前方150°雷达模式](LIDAR_FRONT150.zh-CN.md)：
实机launch默认占据地图来自雷达，RGB-D只用于语义观测；下面决策机制不变。

2026-12-08 新入口 `objectnav_node.py` + `objectnav_physical.launch.py` 复用最终仿真
Q8-C2-semantic-v2 的 C++ `ExplorationFSM` 和 Python `CropPoseTargetReviewer` 继承链。
替换的是传感器、坐标和动作执行接口；运行不依赖 Habitat 包、场景或目标真值。
旧 `target_node.py` + `ExplorationFSM_traj` 留作已记录实验兼容，不是此共享逻辑入口。
2026-12-11新增`navigation.continuous`分支，仍复用本文件的完整决策链；整轮入口默认开启。
规划与视觉异步、观测位姿和当前雷达位姿分离，详见[连续控制说明](NAVIGATION_SESSION.zh-CN.md)。

## 已迁入的决策

1. 检测/SAM 原始候选先进入物体地图，严格保留原 mask 序号，等待同 token/观测编号的
   `ApplyObservation` 和 `DetectionAssociation`。不再逐帧先对前三候选调用 Qwen。
2. 地图融合达到类别门槛，或者同对象最佳合格 crop 的检测分数 **严格 >0.7**，
   才允许首次类别核验；仍需地图有效簇与来源证据。首次只用历史最佳一张。
3. `uncertain` 且本对象尚有观测资格才申请环带；可达已确认替代目标仍可推迟它。
   保留正常 2–3 观测点、基于最佳 crop 实际拍摄位姿的一次备用短弧和单点退化。
4. 到点、朝向、当前映射回执满足后，用严格 Top5 中的 1–5 张做第二次联合核验。
   排序仍按检测分数、完整性、像素数、新旧、原 mask 序号；新拍图未入 Top5 不强加。
   每对象最多两次完整类别核验；48次观测、24次无平移观测预算保留，
   离散模式仍一动作一观测，连续模式按已提交观测编号计数。
5. 多个已确认目标和无前沿候选池继续用原分组比较；比较只改变选择，不将 uncertain
   改为 confirmed，也不篡改 Qwen 分数。地图仍检查可达性和障碍。
6. 实机取消 400 步观测截止。按用户此前要求，实机也不启用按步数放宽候选或晚期最高分兜底；
   无前沿的原有比较仍保留。仿真默认与已验收来源不变。

| 目标类别 | 地图融合门槛 |
| --- | ---: |
| couch / 沙发 | 0.60 |
| tv / 电视 | 0.45 |
| chair / 椅子 | 0.50 |
| toilet / 马桶 | 0.45 |
| bed / 床 | 0.65 |
| potted plant / 盆栽 | 0.40 |
| 新类别，如 backpack / 书包 | 0.50 |

门槛来自原 `llm_answer_hm3d.txt`。`--fusion-threshold` 可以显式覆盖。
简单六类名词自动匹配原 semantic_guard_v2 提示词与 plant 的 adequate/0.60 确认规则。
详细描述保留全文，可用 `--category couch` 指定对应类别门槛及相似物体列表，
不据检测词擅自把完整描述改成类别任务。没有指定/识别类别的新物体用默认门槛。

六类相似物体标签也进入地图用于原语义融合。实机继续使用已有 DINO/SAM，
DINO 阈值 0.4/文本 0.25；仿真原入口对 COCO 类还使用 YOLO，**不能声称感知输出逐像素一致**。
详细描述每个历史视图组成一张 256×256 上下卡片：上为 crop，下为同次拍摄的标框场景；
首审一张、复核最多五张，避免裁剪丢失“桌子上”等关系。六类简单名词仍用原 crop。
此处是自由文本任务的显式适配，不是改写旧仿真提示词。

检测分数用于融合及 Top5；Qwen 的数值和三态决定单独回传。已确认目标不再被
`min(detector,Qwen)` 降分挡回普通检测门槛，但仍需地图几何合格。

## 使用与依赖

默认预览没有硬件、ROS、模型调用：

```bash
python3 -m real_world_test_example.objectnav_node \
  --target '桌子上的书包' --detector-text backpack
```

在现有容器中 source 独立 overlay，启动共享规划器需要彩色相机实际内参：

```bash
source /opt/ros/jazzy/setup.bash
source outputs/build/tracer-front150-20261211/install/setup.bash
# FX/FY/CX/CY 来自当前 CameraInfo.k 的 [0]/[4]/[2]/[5]。
ros2 launch exploration_manager objectnav_physical.launch.py \
  fx_:="$FX" fy_:="$FY" cx_:="$CX" cy_:="$CY"
```

此 launch 不启动传感器、CAN、轨迹执行器或任务触发。默认`occupancy_source:=laser_front150`，
需另启动雷达发布桥；旧RGB-D占据地图需显式`occupancy_source:=depth`。
使用 Tracer Mini 实体外廓、未知空间；底盘外伸部分仍需纳入外廓。
保留其依赖的 tracer-review/point/stop/target overlays。

`objectnav_node --run --output 新目录` 只提交一次静止观测。
额外添加 `--navigate` 才触发规划、按条件调用 Qwen、发送有界动作请求。
默认任务超时 300 秒、Qwen 预算 1 元；`--task-timeout` 和 `--budget-cny` 可配置。
这不是 400 步算法截止，超时结束任务，不放宽目标条件。
不提供 `--detector-text` 时会先调用 Qwen 文字转换；提供它仍保留完整描述核验。
新一轮实测须按 AGENTS.md 等现场放稳确认；历史两张图片授权不覆盖整轮云端核验。

本地 DINO/SAM/BLIP2 服务与 Qwen 配置沿用现有接口。运行目录保存目标/门槛、费用账本、
动作及回执、每观测位姿/分数、对象 Top5 原件、Qwen 真实回答和比较来源。每轮新建目录并重启规划器。

## 真实传感器与执行接口

RGB-D 默认话题同旧入口：彩色、配准深度、CameraInfo；支持实际分辨率、毫米/米输入及去畸变。
TF 必须提供曝光时刻 `world → 彩色光学 frame` 与 `world → base_link`。
RGB-D 配对≤40 ms、采集年龄≤0.5秒；原始深度按实际 K/TF 投影，不伪造 Habitat GPS。
固定 pitch/FOV 和相机相对底盘偏移用于观测距离；到点还单独核对相机光轴朝向。

此外必须有 `/real_world/localization_status`（std_msgs/String JSON）：

```json
{"state":"tracking","source":"rgbd_lidar","stamp_ns":1234567890000000000}
```

`source` 仅允许 `rgbd_lidar`、`lidar`、`rgbd`；时间为 ROS 时钟纳秒，年龄和与深度的差均≤250 ms。
它必须由实际环境定位进程根据跟踪质量发布，不能用常量状态包装 CAN 里程。
CAN-only 或丢失/过期定位不能提交观测。旧 `sensor_node.py` 的 CAN 位姿不满足此接口。

共享动作话题均在 `/real_world/objectnav/`：

- `action_request`：String JSON，包含 task_token/request_id/action、forward_m/yaw_rad、
  max_linear_m_s/max_angular_rad_s/max_duration_s、issued_ns。原离散步长为前进0.25米或转18°，
  初始限速0.03 m/s、0.1 rad/s，每动作最多15秒。
- `action_receipt`：同 token、request_id、action；status=`completed`、stopped=true、
  pose_source 为环境定位来源、stamp_ns 为动作完成停车时刻。下一帧必须在该时刻之后。
- `stop`：Empty；异常、回执失配、任务结束都会发布。执行器应锁定停止而非自动重试。

独立的 [有界动作执行器](ACTION_EXECUTION.zh-CN.md) 已接入此协议，并通过合成ROS
请求/回执/停止测试；环境位姿控制进度，RGB-D/雷达检查障碍，CAN检查故障。
旧5°/10°转向程序和 trajectory server 不接此协议。
新执行器尚未通过真实行走验收；盆栽静止回放因近地未观测和雷达车体附近回波拒绝启动。
还须解决安装/自遮挡、真实地图可达性和物体/承载家具的停止距离，不能把合成回执当作
完整导航成功。`--budget-ledger` 可沿用同一任务账本，`--task-token` 与执行器绑定身份。

## 离线验证

`tests/unit/test_physical_objectnav.py` 覆盖类别/默认阈值、原候选分数、相似类别、
真实投影、身份校验、400步后继续观测、严格Top5、两次调用上限、观测动作预算、
相机朝向、定位来源/时间戳和动作回执。
`tests/integration/test_physical_objectnav.py` 用真实重建的 C++ mapper 检查初始关联；
另以模拟规划端/执行回执驱动完整初审—观测—动作—复核消息链。
仿真原回归及原提示词哈希继续保留。
