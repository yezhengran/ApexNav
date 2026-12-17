# ApexNav Real-world Test Example

整轮实机导航见[雷达主定位、视觉辅助与深度占据图](NAVIGATION_SESSION.zh-CN.md)。
可独立启用 RGB-D 相邻帧运动修正和 RGB-D 规划地图。默认保留
[前方 150° 雷达配置](LIDAR_FRONT150.zh-CN.md)，预览不启动设备。

Tracer Mini 实机首次接线、CAN 一次安装配置及 10 cm 有界测试，见
[Tracer Mini 实机接入](TRACER_MINI.zh-CN.md)。下方原示例仍是 Habitat 连续控制入口。

2026-12-08 实机复用最终版条件初审、Top5 和主动再观测的新入口见
[共享 ObjectNav 状态机](OBJECTNAV_SHARED.zh-CN.md)。算法与真实传感器/执行回执接口已接入，
整机环境定位和 CAN 执行器仍须完成对接及现场验收。

指定单名词或详细描述搜索目标的新实机入口，见
[实机目标输入与感知](TARGET_SEARCH.zh-CN.md)。使用 `--target '靠窗的红色椅子'`；
实机模式不使用仿真按步数切换最高分候选的兜底策略。

This release contains trajectory-generation and MPC control code. Using the supplied scripts, you can perform a real-world test within the Habitat simulator, and the implementation is readily portable to a physical mobile robot.

## Dependencies

Please follow [the main README](../README.md) to set up the ApexNav
environment and the Habitat simulator before running this example.

## Quick Start

> **Note:** All 6 processes below must run in separate terminals with the conda environment and ROS2 sourced:
> ```bash
> conda activate apexnav_ros2
> source /opt/ros/jazzy/setup.bash
> source install/setup.bash
> ```

### ROS2 Build
```bash
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

### Step 1: Run VLM Servers
Start each server in a separate terminal (4 terminals total):
```bash
# Terminal 1
python -m vlm.detector.grounding_dino --port 12181

# Terminal 2
python -m vlm.itm.blip2itm --port 12182

# Terminal 3
python -m vlm.segmentor.sam --port 12183

# Terminal 4
python -m vlm.detector.yolov7 --port 12184
```

### Step 2: Launch RViz Visualization
```bash
# Terminal 5
ros2 launch exploration_manager rviz_traj.launch.py
```

### Step 3: Launch ApexNav Main Algorithm
```bash
# Terminal 6
ros2 launch exploration_manager exploration_traj.launch.py
```

### Step 4: Run Habitat Simulator
```bash
# Terminal 7
python habitat_vel_control.py
```

### Step 5: Run Real-world Test Node
```bash
# Terminal 8
python ./real_world_test_example/real_world_test_habitat.py
```

## Navigation Modes

### Manual Point-to-Point Navigation

Use RViz's *<strong>"2D Pose Estimate"</strong>* tool to set a target pose for direct navigation.

<p align="center" style="font-size: 1.0em;">
  <a href="">
    <img src="../assets/point2point.gif" alt="apexnav_demo1" width="80%">
  </a>
  <br>
</p>

### Autonomous Exploration

Use RViz's *<strong>"2D Goal Pose"</strong>* tool to start autonomous exploration.

<p align="center" style="font-size: 1.0em;">
  <a href="">
    <img src="../assets/auto_search.gif" alt="apexnav_demo2" width="80%">
  </a>
  <br>
</p>

### Object Goal Navigation

Set a target object for the robot to find and navigate to:
```bash
ros2 topic pub /detector/label std_msgs/msg/String "data: 'chair'" --once
```

<p align="center" style="font-size: 1.0em;">
  <a href="">
    <img src="../assets/rviz_show.jpg" alt="rviz_visualization" width="80%">
  </a>
</p>

## Acknowledgment

We would like to acknowledge the contributions of the following projects:
- **[REMANI-Planner](https://github.com/Robotics-STAR-Lab/REMANI-Planner)**: Real-time Whole-body Motion Planning for Mobile Manipulators.
