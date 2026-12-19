# FAV 实机录像与占据地图

当前纯 RGB-D 连续平滑自适应档使用相机定位、建图、找物和避障，不启用雷达。
其他配置仍可选用雷达。每轮用独立目录，
保留成功、失败和中断的数据；不要将原始数据、视频、地图或模型权重提交到Git。
启动任何实机采集/运动前仍需本次准备确认。下面命令是接线说明，不是新的启动授权。

## 保存内容

| 文件 | 用途 |
| --- | --- |
| `sensors/frames/*.npz` | 原始RGB、米制浮点深度、相机内参/畸变、曝光时间、帧号和会话ID |
| `sensors/frames.json` | 相机记录索引；当前按约5Hz取样，并非相机全部30Hz帧 |
| `view/rgbd.mp4` | RGB与彩色深度并排视频；显示深度范围0–5m，黑色表示无效深度 |
| `view/video-manifest.json` | 原始帧SHA256、时间戳、视频帧到原始帧索引和缺帧统计 |
| `view/navigation.mp4` | 带 FAV 标识和标题的同步回放，包含彩色画面、深度、占据地图、规划路线和实测轨迹 |
| `sensors/laser.jsonl`、`sensors/base-poses.json` | 已收到的雷达记录、本轮定位源估计的车身轨迹 |
| `maps/occupancy.npz` | 规划器完整占据栅格、分辨率、原点、坐标系和扫描时间 |
| `maps/occupancy.pgm`、`occupancy.yaml` | 可重新加载的标准地图图像与元数据 |
| `maps/occupancy.png` | 地图预览：黑色障碍、白色空闲、灰色未知；蓝色轨迹、绿色起点、红色终点 |
| `maps/inflated.*` | 同一规划器的障碍膨胀地图，格式同上 |
| `maps/snapshots/*.npz`、`maps/maps.jsonl` | 中间地图和索引，纯 RGB-D 模式随有效深度更新 |
| `maps/trajectory.jsonl` | `/localization/odom` 的带时间戳位姿 |

NPZ栅格为`int8[y,x]`，未知−1、空闲0、占据100；原点为左下角。
PGM/PNG首行为图像顶部，因此导出时翻转Y轴；NPZ不翻转。
纯 RGB-D 整轮入口会把历次有效位姿的底盘中心 25 cm 半径内的未知格补成规划空闲。
地图、轨迹回放和合成视频使用相同的规划图。仅由位姿补出的白格不作为执行器的净空依据。
可用 `--visited-radius-m 0` 复查关闭补图的结果。启用 `--isolated-residuals` 时，
地图与合成视频中的白格还可能包含周围实测为空闲的短时孤立残留。独立的避障图仍会保留
未获深度复核的障碍，停车原因以 `executor/continuous.jsonl` 的记录为准。

## 回放里为什么会出现未知区域

第 018 轮录像和建图输入均约每 200 ms 取样一次。第 019 轮纯 RGB-D 自动恢复配置
保留约 200 ms 录像采样间隔，相机桥改为约每 100 ms 采样一次，
两路按时间戳匹配，未必选择同一帧。位姿估计独立运行。只有深度和相机位姿配对成功、
时间有效且有可用证据时才更新地图。第 017 轮及更早的录像约每秒导出一次地图快照。
纯 RGB-D 避障模式随新深度图发布地图，沿用曝光时间，重复时间戳不发布。
每帧使用当时已有的最近快照。右侧地图时间可能落后于左侧画面。

纯 RGB-D 的默认高度策略 `binary20` 只在每轮开头初始化未知格。获得有效的空闲或占据证据后，
该格只在空闲与占据之间更新。水平范围内有效测得的不超过 20 cm 的表面计入规划空闲证据，
同格确认的高障碍优先。近场检查仍保留低矮物和疑似落差的风险标记。合成视频显示的是规划图。
相机转过一个方向时，近处地面可能仍落在画面下边界外。遮挡、深度缺失、超出水平距离也会留下
从未观测的灰格。详见[第 025 轮离线比较](../docs/experiments/2026-12-19-tracer-binary20.zh-CN.md)。
4.9 至 8 m 的远背景只用于核对旧障碍是否消失，不直接作为建图射线终点。
概率融合只更新有观测依据的栅格。合成视频中浅色表示空闲、近黑色表示占据、蓝灰色表示未知。

第 016 轮原地补图约 72 秒，相机桥输出 360 帧，存档有 72 张占据图。
相邻建图输入的航向变化中位数约 1.05°，按该轮对齐内参计算的水平视场约 55.4°。
约 60 秒时的相机帧 1800 中，约 67% 的像素投影在离地 ±8 cm 范围内，约 0.8% 落在障碍高度带。
该比例按原始深度和位姿估算，排除了两像素图像边缘，未计体素降采样与离群点过滤。
这里的 ±8 cm 仅用于分析画面内容，不是车体的通行阈值。

## 合成连续导航录像

运行[完整导航](NAVIGATION_SESSION.zh-CN.md)后，确认该轮已退出且生成了
`view/video-manifest.json`。在主机仓库根目录执行以下命令。该工具仅读取本地存档，
使用主机上的 Noto Sans CJK、Noto Sans Mono 和 FFmpeg，不接入设备、ROS 或云服务。

```bash
/usr/bin/python3 -m real_world_test_example.offline.navigation_video \
  --run-directory 本轮目录 \
  --ffmpeg /home/yezhengran/miniconda3/envs/unigoal/bin/ffmpeg
```

视频为 1920×1080 H.264，按原录像时间轴播放。每帧用深度曝光时间选择当时已记录的
最近一次地图、位姿和路线，绝不提前展示后续地图数据。地图存档约 1 Hz，左上角标出
对应快照时间。画面范围固定，初始前方朝右。绿色实线为定位估计的轨迹，黄色虚线为
执行器接受的规划路径，圆环为该路线终点，可能是前沿点或中间目标。
转向补图、等待恢复或无有效路线时不画路径。右侧显示控制状态、累计里程与相对航向。
已有同名文件时拒绝覆盖，单独的 RGB-D 录像和原始深度继续保留。

## 单独启动记录组件（早期雷达模式）

独立构建为`outputs/build/tracer-recording-20261211/install/setup.bash`，继承front150及旧overlay。
实机launch开启`map_ros/publish_occupancy_grid`，直接从C++规划器缓冲区导出
`/grid_map/occupancy_grid`与`/grid_map/inflated_grid`（可靠、transient-local、约1Hz）。
时间为最后一个实际应用的扫描时间；没有新扫描时不刷新。仿真默认关闭，不改变建图算法。

在与规划器相同ROS域、同一轮地图生命周期运行：

```bash
python -m real_world_test_example.map_archive \
  --run --output 本轮新目录/maps --seconds 65
```

此组件不打开设备、不发布运动；只读地图与里程。默认不加`--run`只打印输出计划。
中间NPZ逐张原子落盘，JSONL逐条flush；收到中断仍保存已收到的前缀，并明确记为未完成。
地图坐标、尺寸、原点或mapper启动时间改变时拒绝混入同一归档；重启地图请换目录。

传感器仍由[前150°链路](LIDAR_FRONT150.zh-CN.md)独立记录。采集结束后在主机导出视频：

```bash
/usr/bin/python3 -m real_world_test_example.recording_export \
  --source 本轮目录/sensors --output 本轮新目录/view \
  --ffmpeg /home/yezhengran/miniconda3/envs/unigoal/bin/ffmpeg
```

视频按曝光时间生成5fps时间轴，最长保留旧帧0.6秒；更大间断显示缺帧标记。
彩色深度视频仅供查看，定量分析必须读取原始NPZ。编码在采集结束后执行，不阻塞控制线程。
输出目录已存在时拒绝覆盖；编码错误仍保存未完成manifest与ffmpeg日志。

## 本次验证与范围

详见[录像与远起点实验记录](../docs/experiments/2026-12-11-tracer-recording.zh-CN.md)。
旧成功靠近记录已导出视频，并经离线重建验证地图；旧实验原本未运行共享C++地图，
其回放地图明确标记`offline_reconstruction`，不能称为当时使用的在线规划地图。
新任务在运行时直接订阅地图归档，物体识别、地图保存成功也不等于绕障导航已完成。
