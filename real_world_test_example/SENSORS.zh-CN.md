# D435i 与 Tracer Mini 的 ROS2 传感器接入

`sensor_node.py` 接收本机 RGB-D 快照和 SocketCAN 反馈，发布图像、底盘轮里程、TF 和地图深度。它不使用 Habitat，不加载模型，不发送 CAN，不创建速度或轨迹发布器。模型处理与地图更新分属两个进程，避免 Qwen 等待阻塞深度地图。

当前定位是**局部轮里程推算，不是 SLAM**：首个轮距反馈定义 `world` 原点，左右轮累计距离的平均值积分平移，底盘反馈角速度积分航向。没有回环、外部定位校正或已验证的长期漂移精度；重启传感器后必须重启 mapper/目标任务，不能沿用旧地图坐标。

## 启动条件与命令

先启动[主机相机预览](RGBD_PREVIEW.zh-CN.md)。CAN 必须已是 `can0`、500000 bit/s、UP、ERROR-ACTIVE、正常模式。节点只查询已有接口，不调用 sudo、不改变接口配置；无需在容器中额外安装 `ip`。

默认仅显示检查计划，不访问硬件：

```bash
python3 -m real_world_test_example.sensor_node
```

实机实验须提前通知操作者、说明内容和是否运动，并等待设备放稳的本次准备确认。下面命令只采集 20 秒；输出目录必须全新。所有相关 ROS 进程须使用同一个 `ROS_DOMAIN_ID`。

```bash
docker exec -w /workspace/ApexNav -e PYTHONDONTWRITEBYTECODE=1 \
  -e ROS_DOMAIN_ID=190 -e ROS_LOG_DIR=/tmp/apexnav-real-sensors \
  apexnav-jazzy-egl bash -c \
  'source /opt/ros/jazzy/setup.bash && \
   /opt/apexnav_venv/bin/python -m real_world_test_example.sensor_node \
   --run --calibration /workspace/ApexNav/outputs/real_world/measured-mount.json \
   --output /workspace/ApexNav/outputs/real_world/sensors-001 --seconds 20'
```

`--camera-url` 只接受本机 HTTP `/snapshot.npz`。`--seconds` 为 1–3600，默认 30。输出为外参副本、逐帧时间/底盘位姿和总结，不自动录制图像。

## 外参与坐标

外参 JSON 必须包括下列字段，数值需来自安装测量/标定，不要直接套用示例高度：

```json
{
  "parent_frame": "base_link",
  "child_frame": "camera_color_optical_frame",
  "translation_m": [-0.15, 0.0, 0.76],
  "quaternion_xyzw": [-0.5, 0.5, -0.5, 0.5],
  "diagnostic_only": true,
  "source": "格式示例：假设相机水平朝前；不代表本机实际标定"
}
```

`base_link` 采用前 x、左 y、上 z，位于地面上的底盘投影中心；相机采用右 x、下 y、前 z 的光学坐标。外参将光学坐标变换到底盘坐标。四元数顺序为 xyzw，平移单位米。`diagnostic_only=true` 必须另加 `--allow-diagnostic-calibration`，只用于传感器/地图诊断。

2026-12-07 静止地面拟合得到约 0.761 m 高、9.38° 向下，后偏 0.15 m 来自用户估计，偏航尚未测量。因此该文件仍是诊断外参，不能仅把 `diagnostic_only` 改为 false 当作完成标定。

## 数据与时间合同

| 输出 | 约定 |
| --- | --- |
| `/camera/camera/color/image_raw` | 去畸变 RGB8，保留 RGB 采集时间 |
| `/camera/camera/aligned_depth_to_color/image_raw` | 去畸变 32FC1 米制深度，保留深度采集时间 |
| `/camera/camera/color/camera_info` | 实测 K，已去畸变，D 为零 |
| `/localization/odom` | `world` → `base_link`，轮里程反馈时间；协方差仅为临时配置，未做统计标定 |
| TF | 动态 `world` → `base_link`，静态 `base_link` → 光学 frame |
| `/real_world/sensor_pose` | 在**深度采集时刻**插值的世界相机位姿 |
| `/real_world/normalized_depth` | 与 sensor_pose 时间戳相同；uint16，65535 对应 4.99 m，0 无效 |
| `/real_world/sensor_status` | 等待、运行或错误；注明轮里程来源和诊断外参 |
| `/traj_server/stop` | 错误或退出时发出停止请求；不是直接 CAN 停机保证 |

预览 schema v2 必须提供 RealSense `global_time` 时间域；旧的主机更新时间不能代替采集时间。RGB/深度年龄须 ≤0.5 s、时间差 ≤40 ms。空间对齐不等于同时曝光，也没有运动补偿；当前只能用于已验证的低速范围。CAN 使用内核接收时间，队列年龄 ≤0.1 s，必要反馈间隔 ≤0.25 s。相机时间必须落在轮里程历史内，禁止外推。

相机会话切换、时间倒退、图像停止更新、CAN 异常/失联、轮距跳变会使节点终止并记录错误，不自动换原点继续发布。它提供错误检测，但完整底盘控制仍须有独立的命令超时和反馈看门狗，不能把 ROS 停止话题当作已经物理停稳。

与目标感知一起用时，为 `target_node` 加上 **`--external-map-publisher`**；这样目标节点不再创建地图深度/位姿发布器，只产生目标和语义结果。目标点云也按深度采集时刻查询 TF，并同时记录 RGB 时间。默认不加该选项时保留原来单独感知的地图输出。

## 当前验证范围

20 秒真实接收与独立订阅检查通过，随后真实深度已进入 C++ 地图，详见[传感器与静止地图记录](../docs/experiments/2026-12-07-real-sensor-map.zh-CN.md)。这两次均无 CAN 发送增量、无速度命令、无轨迹执行，不涉及外部传图或付费 API。

首次静止地图使用旧示例高度过滤 0.28–1.18 m、膨胀 0.18 m。随后已依据用户手册加入独立 Tracer Mini 初始配置，见[目标与规划入口](TARGET_SEARCH.zh-CN.md)，新参数尚待实机地图复核。地图中的空闲格来自射线更新，不能证明相机近地盲区内没有矮障碍。完成参数、外参和有界执行链验证后，才能做下一阶段闭环运动；当前不能据此宣布整轮自主找物已完成。

用户同意高度采用 76 cm 后，提供 `config/tracer_mini_camera_diagnostic.json` 作为本机初始文件。它仍要求 `--allow-diagnostic-calibration`，不会因采用该高度而自动宣称偏航/完整外参已标定。
