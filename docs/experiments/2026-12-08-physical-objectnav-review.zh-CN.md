# 实机复用最终版 ObjectNav 复查逻辑

- 日期：2026-12-08；分支 `codex/tracer-mini-migration`。
- 开发起点：`d5fbc23fd9e2988af2ddcc53bd62589bf1c17961`；本文件随实现同一提交冻结。
- 用户要求：迁入原目标导航/触发观测/主动再观测机制，实机取消400步停止发起观测；
  其余尽量同仿真。此前要求取消按步数最高分兜底仍保留。
- 假设：复用同一 FSM/复查继承链，能避免旧实机“每帧先审前三候选”与最终版算法分叉。
- 范围：纯离线及合成ROS，不启动相机/雷达/底盘，不调用付费API，不新跑Habitat评测。
  seed/episode集：不适用；此处没有导航成功率。

## 实现与差异

新增 `objectnav_physical.launch.py`，使用 `is_real_world=true + navigation.shared_review=true`
选择原 `ExplorationFSM` 完整 linked-choice/step-sync 状态机。默认旧仿真和旧连续FSM兼容。
新增 `WorldTargetReviewer` 直接继承 `CropPoseTargetReviewer`，提供真实K、光学TF、深度米值
和底盘环境定位，不伪造Habitat坐标。新ROS入口 `objectnav_node.py` 对接原观测屏障、
mapper ID、初审、观测及备用回执、Top5联合核验、跨候选比较。

实机取消Python与C++的400步观测截止，也禁用晚期步数候选放宽和晚期未确认比较；
每对象48动作/24无平移、两次完整类别核验、严格Top5、可达性及无前沿比较保持。
六类融合阈值/相似类别/场景语义提示词沿用缓存；新类别默认0.5且允许显式覆盖。
实际检测仍用已部署DINO/SAM，没有擅自改为仿真的YOLO分流。
简单六类复用semantic_guard_v2；详细描述保留全文，每视图一张crop+同帧场景卡片，
避免“桌子上”等关系因裁剪丢失。Qwen数值、决定、检测分数分别保留。

初始静止观测也处理检测并发布关联：原仿真第0帧只建图的行为不改。
实机地图不套用Habitat欧拉roll检测过滤；语义地图朝向按实际光学Z轴投影到水平面计算，
保留仿真原欧拉角实现。

执行接口只发带身份、单位、速度上限、动作时限的请求；要求对应的环境定位停车回执，
再采集严格晚于完成时刻的RGB-D。环境定位状态必须新鲜，明确为RGBD/雷达来源，CAN-only不接受。
原计划动作0.25m/18°保持，实机请求限速0.03m/s、0.1rad/s、每动作15秒；没有实际发送CAN。

## 检查与修复

- 首次ROS测试暴露第0帧检测未入mapper，因此关联等待超时。物理共享模式已修复，并以真实C++
  mapper确认候选ID与crop资格回传；未用伪造关联绕过。
- 完整消息链测试使用模拟规划端和执行回执，验证原始分数、动作后新图、初审uncertain、
  备用/主观测请求、第二次confirmed和调用次数；不声称模拟回执证明真实移动。
- 针对任意yaw/pitch检查光学前向；仿真原48组prompt哈希及400步边界回归保持。

最终结果：415项Python unit、6个C++程序、9项相关ROS integration全部通过，无跳过。
构建：`outputs/build/tracer-review-20261208/`，`plan_env` 和 `exploration_manager` 成功，
其他四包从原overlays加载。ROS域197；测试进程退出清理。
日志/源码摘要：`outputs/real_world/shared-review-offline-20261208/`（忽略、不推送）。
命令见 `tests/README.md`；使用与阈值见 `real_world_test_example/OBJECTNAV_SHARED.zh-CN.md`。

## 尚待整机验收

已有雷达5°/10°转向程序和CAN里程传感器不是新请求/回执协议的自动后端。
需要接通持续环境定位质量输出、真实TF、实时RGB-D/雷达碰撞检查和有界CAN执行器，
并按逐次准备确认完成现场验证。此次不宣称完整现实导航完成；旧连续入口也未被误标为完整C2。
未来整轮Qwen核验须明确图片与预算授权，不能复用历史仅两张图授权。
