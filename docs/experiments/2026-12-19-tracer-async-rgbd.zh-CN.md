# FAV 异步 RGB-D 建图与规划 · 离线验证

基线 `11f3851`。第 022 轮混合前沿规划三次耗时约 211、236、221 ms。最后 7 秒相机桥从深度曝光到发布的中位延迟约 175 ms。深度积分、地图发布和路线搜索原来同属默认互斥回调组。假设将建图移出该组能减少规划造成的等待，同时保留 400 ms 运动门槛。无实机输入、无随机种子或 Habitat episode。

## 实现

- 纯 RGB-D `observed20` 默认打开 `--async-mapping`。独立回调组负责深度积分、动态清除、膨胀、距离场和避障图发布。规划组只在入口接收完成的地图快照，待接收快照最多一张，保留更新范围和按时间戳索引的可见格。建图不会覆盖正在搜索的地图。
- `--horizontal-range-m 3.0` 按相机与点之间的水平 XY 距离过滤新增证据，保留旧近距证据。超距点不用于生成目标点云或测距，不裁剪原始录像。用 `--no-async-mapping --horizontal-range-m 0` 回到同步和无新增限距模式。
- 异步零速恢复窗口 6 秒，停稳核验上限 3 秒，重复超时不重置总时限。持续位姿丢失上限 2 秒。恢复仍要求静止反馈、至少三帧有效新位姿、故障后的新地图和新运动路线。地图和位姿超 400 ms、正在等待或无有效反馈时不前进。

## 验证

- 独立构建 `outputs/build/fav-async-rgbd-20261219/install/setup.bash`。671 项 Python 单元测试、11 项 ROS 集成测试通过。其中合成墙面测试覆盖移动相机、水平距离与光轴深度不同、超距未知、接近后入图和远离后保留。合成目标验证异步快照能驱动共享规划器的实测靠近流程。
- `tests/integration/async_mapping_stress.cpp` 使用独立 ROS 域、真实 SDF 建图代码和合成深度。规划组占用 700 ms 期间避障图更新 8 次，规划组在计算中保持原格子，下一次读取切换到新图。测试未加载底盘执行器。
- 从第 022 轮存档中按原始时间间隔发送 486 对已配准图像及位姿。每帧重新赋回放时钟的发送时间作测试输入，收到同一时间戳的三张地图才记结果。延迟中位数 14.9 ms，P95 为 23.1 ms，最大值 34.0 ms。此指标不包括实机采集、定位和规划，不代表整机端到端时延。末帧已知格中心距起点最大约 2.98 m。
- 本地数据 `experiment_notes/tracer-mini-bringup-20261207/plant-022-async-20261219/observed20-final/`，其中 `counts.json` 每行依次为帧编号、发布至收到三图的毫秒数、空闲格数、占据格数、未知格数、风险格数、规划空闲且有风险的格数。

## 复核合成压力测试

在项目根目录、空闲 ROS 隔离域运行。以下命令复用本次构建的头文件和库路径。

```bash
docker exec -w /workspace/ApexNav -e OPENBLAS_NUM_THREADS=1 apexnav-jazzy-egl bash -lc 'source /opt/ros/jazzy/setup.bash && source outputs/build/fav-async-rgbd-20261219/install/setup.bash && export ROS_DOMAIN_ID=195 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR=/tmp/fav-async-probe &&
  includes=$(sed -n "s/^CXX_INCLUDES = //p" outputs/build/fav-async-rgbd-20261219/build/plan_env/CMakeFiles/plan_env_lib.dir/flags.make) &&
  g++ -std=c++17 -O1 $includes tests/integration/async_mapping_stress.cpp -o /tmp/fav-async-map-probe -Loutputs/build/fav-async-rgbd-20261219/install/plan_env/lib -L/opt/ros/jazzy/lib -lplan_env_lib -lrclcpp -lrcutils -lrmw -lrcl -lplan_env__rosidl_typesupport_cpp -lsensor_msgs__rosidl_typesupport_cpp -lnav_msgs__rosidl_typesupport_cpp -llibstatistics_collector -lrcl_interfaces__rosidl_typesupport_cpp -lstatistics_msgs__rosidl_typesupport_cpp -ltracetools -lrosidl_typesupport_cpp -pthread &&
  /tmp/fav-async-map-probe'
```
