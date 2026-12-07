# 2026-12-07 实机传感器与静止地图验证

## 假设、来源与范围

假设：主机 D435i 的 global_time RGB-D 可与 CAN 内核接收时间下的轮里程历史对齐，独立发布到 Jazzy ROS2，并持续更新 C++ 地图；模型调用不应阻塞这一路深度输入。

分支 `codex/tracer-mini-migration`，开发基准 `b0ff6d9881c98779e974918aee082ec3d1738a5e`，本次新增传感器代码。地图/规划二进制沿用 `outputs/build/tracer-target-20261207/install/`，未改 C++。实际静止建图的四个运行源码副本与 SHA256 在本地 `outputs/real_world/map-static-20261207-001/source-snapshot/`、`source-hashes.json`；sensor_node SHA256 `da76fc7d6023595f8112e10119781400d885741a50045748ed1de829b4caadb6`。

无 Habitat、无仿真 episode/seed 集、无检测模型或 Qwen 调用、无底盘运动。外参地面拟合的 RANSAC seed 为 17。用户要求以后每次实机实验前通知并等待笔记本放稳，本次静止地图检查已收到明确准备确认。

## 运行配置

- 主机 D435i：640×480、RGB/深度 30 Hz，loopback 快照约 10 Hz；SDK global_time 已启用。RGB 与深度各自保留采集时间，而非服务处理完成时间。
- CAN：500 kbit/s、UP、ERROR-ACTIVE；仅接收 0x211/0x221/0x311 和错误帧。轮距平均积分平移，底盘角速度积分航向；首帧定义局部原点，不是 SLAM。
- ROS_DOMAIN_ID=190；图像采集时间内插轮里程，地图深度与相机位姿严格同戳；RGB 另可在其采集时间查询 TF。
- 诊断外参：后偏 0.15 m 来自用户估计、地面拟合高 0.76093 m、俯角 9.37685°，偏航尚未测量；明确 `diagnostic_only=true`。用户随后同意高度按 76 cm 配置，但偏航/完整外参仍未验收。
- 地图：20×20 m、分辨率 0.05 m；本次保持原示例高度过滤 0.28–1.18 m、virtual_ground -0.34 m、膨胀 0.18 m，**仅检验输入链路，不作为实机通行配置验收**。

## 诊断失败及修正

首次容器运行发现没有 `ip` 可执行文件；改用内核 RTM_GETLINK 只读查询，没有安装软件或改变权限。Python 3.12 未导出 CAN_RAW_ERR_FILTER，按本机 Linux UAPI 使用枚举值 2。

第 002 次接收超时，实际底盘持续广播正常。原因是普通 CAN_RAW_FILTER 掩码误含 CAN_ERR_FLAG，普通反馈被分到错误接收列表；按 Linux SocketCAN 语义修正为 EFF/RTR/SFF 掩码 0xC00007FF，错误帧单独订阅。单元测试增加该回归。依据：[Linux SocketCAN 文档](https://docs.kernel.org/networking/can.html#can-filter-usage-optimisation)及本机 `linux/can.h`。失败目录和无发送增量记录均保留。

## 实测结果

| 检查 | 20 秒传感器验证（003） | 20 秒静止地图（001） |
| --- | ---: | ---: |
| 采集发布 RGB-D 组数 | 199 | 198 |
| 轮里程消息 | 906 | 904 |
| 最大 RGB 到处理结束年龄 | 97.1 ms | 87.6 ms |
| 最大 RGB/深度采集时间差 | 11.3 ms | 16.7 ms |
| CAN TX 前/后 | 1150 / 1150 | 1150 / 1150 |
| 速度发布器 / 已接收轨迹 | 0 / 未启动规划器 | 0 / 0 |
| 错误 | 无 | 无 |

独立订阅端收到 197 RGB、196 深度、199 CameraInfo、198 地图深度、199 位姿、906 轮里程；197 个 RGB 采集时间的 TF 查询成功，198 对地图深度/位姿同戳，196 份地图深度保留对应原始深度时间。图像使用 sensor-data QoS，订阅数量不强求与源端完全一致。

静止地图收到 196 次三维深度点云和过滤点云、83 次格网发布。末次非空云为 247948 个深度点、6551 个高度过滤点、2683 个 occupied 格、1036 个 free 格；规划 FSM 始终处于 INIT，没有目标置信阈值或探索触发。地图图示在本地 `map-preview.png`。

近处空闲格来自射线更新，不能据此证明相机近地盲区内没有矮障碍。尚未验收整机外廓、地面过滤、低矮/细小障碍保持、外参、闭环定位、轨迹停止与 CAN 执行。此次结果不等于自主找物完成。

## 离线验证与原始目录

287 项 unit、11 项 ROS integration 全部通过；随后目标点云切换为深度采集时间，再跑受影响的 3 项目标 ROS 集成用例通过。涵盖 global_time/图像年龄、轮距回绕/跳变、只读内核查询、无发送 CAN 接收器、相机重启/CAN 丢失终止、失败留证、深度/位姿同戳、目标节点不重复发布地图。未运行正式评测或付费 API。

原始目录均忽略，不提交图像、日志或完整手册：

- `outputs/real_world/sensor-bridge-preflight-20261207/`：global_time 快照与诊断外参。
- `outputs/real_world/sensor-bridge-live-20261207-001/`、`-002/`：启动失败记录。
- `outputs/real_world/sensor-bridge-live-20261207-003/`：成功传感器总结与独立订阅审计。
- `outputs/real_world/map-static-20261207-001/`：地图点云、参数、日志、源码快照、图示与无运动审计。
- `experiment_notes/tracer-mini-bringup-20261207/sensor-bridge-tools/`：本地两次审计脚本。

使用入口与时间/坐标合同见[传感器接入说明](../../real_world_test_example/SENSORS.zh-CN.md)。
