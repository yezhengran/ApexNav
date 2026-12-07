# D435i 本机实时预览

`rgbd_viewer.py` 提供左右并排的 RGB 和对齐深度画面，便于调整固定支架。它不依赖 Habitat 或 ROS，不创建 CAN socket，不启动检测模型或外部 API。

在主机项目根目录，用已安装 `pyrealsense2`、`numpy`、`Pillow` 的 Python 运行：

```bash
python -m real_world_test_example.rgbd_viewer \
  --target '桌子上的书包' --seconds 1800
```

2026-12-07 本机已验证的临时环境为 `/tmp/apexnav-d435i-check-4vn64rhk/bin/python`；可用它替换命令中的 `python`。临时目录被清理后，应使用另一个装有这三个依赖的环境。当前 Jazzy 容器没有直通相机 USB，因此预览在主机运行，不修改容器权限。

打开 <http://127.0.0.1:8765/>。只绑定本机回环地址；`--port` 可换端口。采集 RGB/深度均为 640×480、30 Hz，深度对齐到彩色，预览约 10 Hz。当前仅选择产品 ID `0B3A` 的一台 D435i；有多台时拒绝自动选取。

- 左侧 RGB，右侧深度；固定 0.2–5 m 色标，红近蓝远，黑色为无有效深度。
- 点击左右任意画面，同步显示该像素周围 5×5 有效深度的中位数。单位米，沿相机光轴，**不是底盘到物体的地面距离**。
- 白色圈仅为测距位置；`--target` 仅改变页面标签，不代表已经检测或确认目标。
- 超过 1 秒没有新帧或相机报错时，停止交付图像并显示过期提示，不能将冻结画面当成实时画面。
- 点击“停止预览 / 释放相机”、Ctrl+C 或时限到达后释放相机。默认 30 分钟，最长 2 小时；不要同时让另一个 RealSense 驱动独占同一相机。

`/snapshot.npz` 返回成对 RGB、米制对齐深度、内参、畸变、帧号和主机更新时间。schema v2 另提供会话 `session_id`、`rgb_stamp`、`depth_stamp` 和 `clock_domain`：启用并验证 RealSense `global_time` 后保留各自的采集时间；不可用时明确标记 `unmapped_hardware_clock`，不以主机更新时间冒充。旧字段 `stamp` 仍只表示主机更新时间。预览默认不保存录像或帧。

[ROS2 传感器节点](SENSORS.zh-CN.md)仅接受 schema v2 的有效 global_time，并与内核 CAN 接收时间下的轮里程历史插值配对；这不代表 RGB/深度同时曝光或完成相机外参标定。

当前使用的固定俯角由用户选择；近处地面覆盖和相机相对底盘位姿仍须在正式导航集成中处理。前进 10 cm 的联合检查见[实机 RGB-D 与书包验证记录](../docs/experiments/2026-12-07-rgbd-backpack-validation.zh-CN.md)。
