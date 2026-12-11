# 实机录像与占据地图保存

前方150°雷达提供占据地图与定位，RGB-D提供物体观测。每轮用独立目录，
保留成功、失败和中断的数据；不要将原始数据、视频、地图或模型权重提交到Git。
启动任何实机采集/运动前仍需本次准备确认。下面命令是接线说明，不是新的启动授权。

## 保存内容

| 文件 | 用途 |
| --- | --- |
| `sensors/frames/*.npz` | 原始RGB、米制浮点深度、相机内参/畸变、曝光时间、帧号和会话ID |
| `sensors/frames.json` | 相机记录索引；当前按约5Hz取样，并非相机全部30Hz帧 |
| `view/rgbd.mp4` | RGB与彩色深度并排视频；显示深度范围0–5m，黑色表示无效深度 |
| `view/video-manifest.json` | 原始帧SHA256、时间戳、视频帧到原始帧索引和缺帧统计 |
| `sensors/laser.jsonl`、`base-poses.json` | 完整原生雷达记录、前150°定位得到的车身轨迹 |
| `maps/occupancy.npz` | 规划器完整占据栅格、分辨率、原点、坐标系和扫描时间 |
| `maps/occupancy.pgm`、`occupancy.yaml` | 可重新加载的标准地图图像与元数据 |
| `maps/occupancy.png` | 地图预览：黑色障碍、白色空闲、灰色未知；蓝色轨迹、绿色起点、红色终点 |
| `maps/inflated.*` | 同一规划器的障碍膨胀地图，格式同上 |
| `maps/snapshots/*.npz`、`maps/maps.jsonl` | 约1Hz中间地图及索引，可查看建图过程 |
| `maps/trajectory.jsonl` | `/localization/odom`的带时间戳位姿；本模式由雷达桥发布 |

NPZ栅格为`int8[y,x]`，未知−1、空闲0、占据100；原点为左下角。
PGM/PNG首行为图像顶部，因此导出时翻转Y轴；NPZ不翻转。
地图覆盖未观测区域，不把遮挡/扇区外射线或灰色格子自动当作空地。

## 启动记录组件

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
