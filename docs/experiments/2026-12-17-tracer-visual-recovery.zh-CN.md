# 2026-12-17 视觉超时停车恢复与 RGB-D 间隔采样

## 问题与假设

[第 011 轮](2026-12-17-tracer-plant-011.zh-CN.md)使用 `7c47fb3`。相机桥读到年龄
502 ms 的位姿后退出。现场计算变慢的具体原因尚未确定。验证假设是将原始图像写盘和
建图输入降到约 5 Hz，并允许短时积压时停稳重规划，可以使导航跨过这类中断。
本次为离线诊断，未新启实机、模型服务或云端核验，无 Habitat episode。

代码 `2ac7ddad0de4278c235b785b5d9c30654ad52d16`，基于 `f04fd0c`。
构建 `outputs/build/tracer-visual-recovery-20261217/install/setup.bash`。
已核对规划节点与 plan_env 动态库路径。使用连续平滑自适应档，RGB-D 直接定位和建图，
前 150° 雷达独立避障。启用 `--visual-recovery --rgbd-interval-ms 200`，
PnP seed 7，OpenCV 3 线程。参数与回退方式见[实机说明](../../real_world_test_example/NAVIGATION_SESSION.zh-CN.md)。

参考 Nav2 的[等待和重新规划](https://github.com/ros-navigation/navigation2/blob/main/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml)
及[传感器超时停车](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/core_servers/collision_monitor/configuring_collision_monitor_node/)。
继续使用原有 ApexNav 状态机。以下阈值由本项目设置。

- 位姿超过 400 ms 或地图超过 500 ms 时发布零速，撤销原路线，拒绝给过期样本刷新时间戳。
- 积压仅可短暂等待，数据年龄和等待各限 2 秒。恢复需要同一会话至少 3 个新位姿、
  0.5 秒停稳证据、可用地图与避障输入，且收到规划器的新路线编号。整个恢复过程限 3 秒。
- 相机保持开启，定位仍优先获取新帧。存档和建图分别按曝光时间和轮询间隔采样，
  保留真实时间戳。间隔采样会减少原始图像，无法从 5 Hz 存档重算所有约 10 Hz 定位输入。

## 回放与验证

输入取自 `experiment_notes/tracer-mini-bringup-20261207/plant-continuous-objectnav-20261217-011/sensors/frames/`。
在隔离 ROS 域 193 中按原曝光节奏回放，用本地 HTTP 替代相机。视觉计算、存档和
ROS 相机桥走实际代码。以下结果统计的是发给建图的深度和位姿，不代表完成整车导航。

| 回放 | 视觉位姿 | 保存图像对 | 建图输入 | 结果 |
| --- | ---: | ---: | ---: | --- |
| 36 秒，中途注入 3 次约 235 ms 解算 | 354 | 180 | 175 | 约 4.85 Hz，相机桥正常结束 |
| 37 秒，在原故障帧 1050、1059、1068 加入约 235 ms 解算，保留原 300 ms 帧间隔 | 368 | 186 | 184 | 约 4.98 Hz，相机桥正常结束 |

第二组中，相邻更新之间旧位姿年龄最高 665 ms，实际发布时新位姿最大年龄 395 ms。
相机桥记录 3 次等待。故障段后又解出 16 个位姿并送出 7 帧建图输入，最后一帧为 1113。
最终估计前向 0.602 m、左向 0.253 m、左偏 27.87°。两组写盘均按实际文件核过帧号，
临时副本已释放。回放脚本与指标在本机 `experiment_notes/tracer-mini-bringup-20261207/plant-011-validation/`
的 `replay.py`、`replay_exact.py`、`replay02/`、`exact01/` 下。

单元测试 620 项、C++ 测试 7 项通过。ROS 域 191 中运行连续导航、传感器、RGB-D 建图、
实机目标导航 4 组共 41 项集成测试，全部通过。模拟底盘冻结位姿 820 ms 时，
等待期间始终零速，收到新路线才恢复。若规划器没有返回新路线则零速退出。
C++ 规划器测试另行验证了错误任务、旧路线和未停稳的确认均不能解除等待。

实际相机断流导致相邻曝光相隔超过 0.5 秒、失去纹理、会话重置或硬件故障仍可提前退出。
恢复成功率及行驶连续性需另行实测，离线结果不能说明已抵达盆栽。
