# 前方150°雷达定位、占据地图与视觉找物

本页介绍 2026-12-11 的默认配置。雷达提供定位、二维占据地图、避障和运动指标，
RGB-D 提供目标检测、分割、物体距离与观测证据。2026-12-17 新增
[视觉辅助与独立 RGB-D 规划地图](NAVIGATION_SESSION.zh-CN.md)，雷达始终使用自身的扫描做配准。

## 扇区与坐标

- `scan_profile=front150`：以`base_link`正前方为0°，只使用左右各75°。
  按雷达安装yaw修正后选束，不按原始数组中点直接切片。当前估计安装yaw为−1.36°。
- URG仍采集原生扫描，软件过滤扇区；原始数据完整留档。不是让机械扫描头只转150°。
  定位、目标参考帧配准、碰撞和C++栅格入口均采用该范围。
- 扇区外、无效或自遮挡射线不清空栅格。历史已经观测的区域可保留；未观测侧后方仍未知。
  安装朝向导致原生扫描无法覆盖正前方±75°时拒绝启动定位。
- 激光坐标通过完整平移/yaw外参转到车身中心，扣除传感器杠杆臂。
  `/localization/odom`、TF、动作进度/停车判断均使用同一雷达历史，无CAN位姿回退。
  CAN仍承担发送速度、故障与独立行程预算检查。

## 150°宽松定位配置

用户随后要求放宽定位条件，新增`front150_relaxed`，仅作为`front150`的默认配准配置。
原`full`仍默认`strict`；离线比较可显式指定`registration_profile='strict'`。
配置定义在`laser_registration.py::POLICIES`，实际使用的profile和质量量写入位姿记录。

| 条件 | strict | front150_relaxed |
| --- | ---: | ---: |
| 最少表面样本/匹配点 | 40 | 24 |
| 最低重叠率 | 55% | 35% |
| 对应点搜索距离 | 10cm | 15cm |
| 归一化信息矩阵最小/最大特征值比 | 0.002 | 0.0005 |
| 残差中位数上限 | 2cm | 3.5cm |
| 尾部残差门槛 | P90≤4cm | P80≤8cm |
| 最大求解迭代 | 30 | 50 |
| 常规收敛平移/角度增量 | 0.1mm / 0.0001rad | 1mm / 0.0005rad |
| 一次数值回退收敛增量 | 1mm / 0.0005rad | 3mm / 0.0015rad |
| 正反向闭合差上限 | 1.5cm / 0.5° | 2.5cm / 1° |

P90实际残差仍完整记录，不把P80改名为P90。上述是接受门槛，不是定位精度承诺。
完全退化、缺帧、过期、单次大跳变、正反向明显冲突仍拒绝，不用零位姿或底盘积分伪造成功。
低速、失联/异常与总时限停车保持；没有因此扩大任何一次实机运动授权。

## 运行链路

新入口默认只输出计划，无硬件访问：

```bash
python3 -m real_world_test_example.lidar_navigation
python3 -m real_world_test_example.lidar_mapping_node
python3 -m real_world_test_example.action_executor_node
```

实际实验仍须说明内容、时长、是否运动并等待本次准备确认。下面是组件接线说明，
不是一键开动或新实验授权；每轮新建记录目录并重启地图，不复用旧世界原点：

1. 主机`lidar_navigation --record --output 新目录 --scans 50`：雷达50帧、约5秒；
   `--scans 600`约60秒，驱动外层70秒硬界。`--with-camera`才开启RGB-D预览/记录；
   不发布CAN。定位异常保持拒绝，同时排空同一次有限采集并验证雷达关闭。
2. 在捕获已有两帧新鲜定位后，ROS进程`lidar_mapping_node --run --sensor-directory 同目录
   --seconds 55`发布裁剪扫描、同步激光原点、车身里程、TF和定位状态。
   它只读取记录器的原子快照，不打开任何设备；相机故障不会中断这条定位/地图链。
   主机/容器路径使用各自对应的同一bind mount，不把主机绝对路径直接当容器路径。
3. 需要找物时，`sensor_node --run --camera-only --environment-pose 同目录/environment-pose.json
   --calibration 当前固定角度标定.json --output 新相机桥目录`发布RGB-D/内参和相机静态TF。
   不发布里程、定位状态或旧相机占据地图输入。诊断标定需显式
   `--allow-diagnostic-calibration`。物体点云投影仍使用RGB-D深度和雷达插值得到的拍摄位姿。
4. 容器source新的`outputs/build/tracer-front150-20261211/install/setup.bash`，启动
   `objectnav_physical.launch.py`，填写当前彩色相机`fx_/fy_/cx_/cy_`。
   默认`occupancy_source:=laser_front150`。`/real_world/front_scan`与
   `/real_world/laser_pose`必须同时间戳；地图独立随雷达更新，不等视觉推理。
5. `objectnav_node`沿用原目标输入、融合/初审/主动再观测/Top5逻辑。地图中没有新鲜雷达数据
   时拒绝提交观测。桌面物体可以落在二维雷达扫描面未占据的格子，保留为语义候选，
   **不会由物体点云或相机深度写入障碍/自由栅格**。
6. `action_executor_node`默认`--scan-profile front150 --collision-source lidar-plane`。
   执行还需要本轮运动授权、任务token和明确有限预算。起点空地只可由本轮现场确认后
   显式设`--initial-clearance-m`，最多0.4m；不是雷达测量。需要时继续传已确认的
   `--laser-self-mask`以保留支架/电脑的实际外廓，不因裁掉侧向射线而缩小机器人。

旧全视野双源执行可显式用`--scan-profile full --collision-source rgbd-lidar`；
旧深度占据地图需`occupancy_source:=depth`。原仿真launch和默认算法阈值不变。
已核验目标的`target_approach`也默认front150，但它仍是有限直接靠近实验，不是完整探索FSM。

## 回放与边界

需要保留RGB-D视频、米制原始深度、占据栅格及轨迹时，见[实机记录说明](RECORDING.zh-CN.md)。
地图导出采用`tracer-recording-20261211`独立overlay，不从可视化点云反推空闲区域。

```bash
python3 -m real_world_test_example.replay_front150 \
  --laser-jsonl 已保存的laser.jsonl --output 新回放报告.json
# 同一150°数据使用旧严格门槛比较：额外加 --registration-profile strict
```

回放验证的是归档数据，不代表当前设备健康或现场通道可通行。完整结果见
[本次验证记录](../docs/experiments/2026-12-11-tracer-front150.zh-CN.md)。

这是关键帧雷达里程累计建立的局部二维地图，尚无通用全局重定位/长期闭环优化。
150°前视可以随转动逐步补图，但不能实时看到侧后方；单面长墙仍可能缺乏平移约束。
约25cm高的扫描面看不到所有低矮物和桌面悬空部分。相机不参与占据地图后，
这部分高度覆盖也不会自动补齐。当前完整自主盆栽任务仍需新的现场联合验收。

完整共享FSM的有界执行、录像和地图编排入口见[整轮导航](NAVIGATION_SESSION.zh-CN.md)。
