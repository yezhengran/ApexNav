<div align="center">
  <h1>FAV</h1>
  <p><strong>基于语义记忆与自适应视角观测的目标导航</strong></p>
  <p>ROS 2 Jazzy · Habitat / HM3Dv2 · Tracer Mini / RGB-D</p>
  <p><a href="docs/OBJECTNAV_DESIGN.zh-CN.md">方法设计</a> · <a href="docs/experiments/2026-12-21-tracer-plant-035.zh-CN.md">实机案例</a> · <a href="docs/EXPERIMENT_SUMMARY.zh-CN.md">仿真评测</a> · <a href="docker/README.md">环境配置</a></p>
</div>

给机器人一个目标，例如“盆栽”或“桌上的书包”。它从空白地图出发，探索尚未看清的区域，把从不同位置拍到的同一物体关联起来，再选择可达的观测点靠近目标。

FAV 在 [ApexNav](https://github.com/Robotics-STAR-Lab/ApexNav) 的目标中心语义融合与前沿探索基础上，引入**物体级语义记忆、自适应视角观测和大小模型分层协作**。仿真和实机复用目标决策状态机，实机直接使用传感器和底盘反馈，无需运行 Habitat。

## 三项核心设计

### 1. 语义记忆 · 同一物体，三种置信度

地图为候选物分配 ID，把跨帧检测、分割掩码、拍摄位姿和复查结果关联到同一物体。三种分数分别回答不同问题，按决策阶段使用。

| 信号 | 代表什么 | 如何影响导航 |
| --- | --- | --- |
| **融合置信度** | 多次观测对同一物体的支持程度，按观测点数加权更新 | 达到类别门槛可触发首轮核验。探索时优先参考已确认候选，同级优先参考融合分数高的候选 |
| **Crop 置信度** | 单张候选裁剪图对应的原始检测分数 | 每个物体保留最多 5 张合格图。最佳图的分数严格大于 0.70 时，也可触发首轮核验 |
| **Qwen 置信度** | 视觉语言模型对目标匹配程度的判断 | 结合图像质量和类别判断，记录确认、否定或不确定。已否定候选退出前沿引导，不确定候选可申请补充观测 |

首轮核验只用最佳图。多个物体需要比较时，每个物体各取一张代表图，比较结果只决定优先访问谁，原有类别判断和分数保持不变。

[地图融合](src/planner/plan_env/src/object_map2d.cpp) · [复查触发与候选比较](vlm/choice_review.py) · [Top 5 与决策规则](vlm/annular_review.py)

### 2. 自适应视角观测 · 根据可见性选择下一站

1. 在已知空闲区与未知区的交界处**选择探索前沿**。发现有效候选后，优先选择能缩短与候选物距离的可达前沿。
2. 首轮核验不确定且满足观测条件时，利用 RGB-D 估计物体范围，结合相机高度、固定俯仰和视场角**计算观测距离**。在目标周围的环带上筛选可达、能看清目标的视点。
3. 常规方案选择 2–3 个视点。若出发前找不到可行方案，可依据最佳图的拍摄位姿改搜一段短弧，必要时只取一个视点。补拍后从更新的 Top 5 里选取 1–5 张图**联合复查**，每个物体最多两次完整类别核验。
4. **靠近目标**时，实机沿用前沿搜索的路径检查，在目标附近选择可达观测点。规划时检查障碍膨胀区、车身外廓和转向空间，停车时再用近期测距和朝向核对是否到达。

[成像几何](vlm/framing_review.py) · [视点搜索](src/planner/exploration_manager/include/exploration_manager/active_view.h) · [备用视角](vlm/crop_pose_review.py) · [实机靠近](src/planner/exploration_manager/include/exploration_manager/physical_approach.h)

### 3. 分层架构 · 小脑连续执行，大脑按需判断

```mermaid
flowchart TD
    A["RGB-D 观测"] --> B["本地感知 · 检测、分割与场景匹配"]
    B --> C["语义记忆 · 物体 ID、位置与 Top 5"]
    C -->|满足核验条件| D["大脑 · Qwen 类别核验与候选比较"]
    D -->|置信度与判断| C
    A --> E["视觉定位与占据建图"]
    C --> F["ROS 2 规划 · 选前沿、换视角、靠近目标"]
    E --> F
    E --> G["小脑 · 路径跟踪、避障与底盘反馈"]
    F -->|可行路线| G
    G -->|移动后继续观测| A
```

**小脑**将本地视觉模型与运动控制分开调度。Grounding DINO 检测候选，MobileSAM 提取掩码，BLIP2 评估场景与文本的匹配程度。建图、规划和底盘控制可以在视觉推理期间继续运行。执行器独立接收 CAN 反馈，检查地图与位姿是否及时更新。

**大脑**按需调用 Qwen 核验或比较候选物。ROS 2 状态机结合语义判断和地图可达性选择动作。等待核验时，执行器持续发送零速并检查底盘反馈。这样，控制循环无需为每条指令等待一次大模型推理。

[实机感知与调度](real_world_test_example/objectnav_node.py) · [探索状态机](src/planner/exploration_manager/src/exploration_fsm.cpp) · [连续控制](real_world_test_example/continuous_executor.py)

## 实机案例 · 从空白地图找到盆栽

[第 035 轮实验](docs/experiments/2026-12-21-tracer-plant-035.zh-CN.md)使用 Tracer Mini 和 D435i，依靠 RGB-D 完成定位、建图、识别与避障。机器人自主环视、选择前沿，最后停在盆栽前约 **56 厘米**，现场确认到达。

| 实测环节 | 第 035 轮记录 |
| --- | --- |
| 记住候选 | 第 306 次语义观测时，最佳 Crop 得分 0.6999，融合分数 0.6745。后者达到盆栽门槛 0.40，触发核验 |
| 处理不确定性 | Qwen 给出 0.70 的目标置信度，同时判定画面证据不足。系统保留“不确定”状态。未找到可行补拍视点，继续用该候选引导前沿探索 |
| 选路靠近 | 第 86 条路线选中更接近候选的前沿，第 103 条路线转入观测点靠近。最终 RGB-D 估算车头间距 55.9 厘米 |
| 分层执行 | 464 次语义观测触发 1 次 Qwen 核验，耗时约 2.48 秒。16,947 条 CAN 速度指令的发送间隔中位数为 20.08 毫秒，P95 为 20.92 毫秒 |

指令间隔包含零速等待，反映该次实验的底盘控制节奏。感知到动作的端到端延迟需要单独测量。实机结果与仿真成功率分别统计。

## 快速开始

```bash
git clone --branch codex/tracer-mini-migration git@github.com:yezhengran/FAV.git
cd FAV
```

| 任务 | 入口 |
| --- | --- |
| 配置开发环境 | [Docker 与 ROS 2 Jazzy](docker/README.md) · [测试说明](tests/README.md) |
| 配置实机 | [Tracer Mini 接线与底盘](real_world_test_example/TRACER_MINI.zh-CN.md) · [指定目标与详细描述](real_world_test_example/TARGET_SEARCH.zh-CN.md) |
| 运行纯 RGB-D 导航 | [整轮导航与离线预览](real_world_test_example/NAVIGATION_SESSION.zh-CN.md) · [共享决策逻辑](real_world_test_example/OBJECTNAV_SHARED.zh-CN.md) |
| 查看实验结果 | [录像、占据地图与规划路线](real_world_test_example/RECORDING.zh-CN.md) · [第 035 轮及三倍速导出方法](docs/experiments/2026-12-21-tracer-plant-035.zh-CN.md) |
| 开发与复现 | [设计与模块维护](docs/OBJECTNAV_DESIGN.zh-CN.md) · [协作规则](AGENTS.md) · [版本档案](docs/OBJECTNAV_VERSIONS.zh-CN.md) · [历史交接](docs/OBJECTNAV_HANDOFF.zh-CN.md) |

主机项目目录为 `FAV`，已有容器沿用 `/workspace/ApexNav`。实机运动前须完成当轮现场检查和准备确认。云端核验需要本轮图像发送授权与预算。原始录像、地图和凭据留在本地。

## 仿真评测

仿真基准分支为 `codex/objectnav-annular-top5`。在 HM3Dv2 验证集上，**Q8-C2-semantic-v2** 重测床、沙发、电视三类共 487 例，成功 385 例（79.06%）。与保留的其他三类 513 例合并后，混合结果为 **772/1000（77.20%）**。评测范围、基线和配对变化见[实验总结](docs/EXPERIMENT_SUMMARY.zh-CN.md)。

<details>
<summary>展开原生环境安装、数据集准备与 Habitat 运行命令</summary>

## Installation
> Tested on Ubuntu 24.04 with ROS2 Jazzy and Python 3.12

For the reproducible NVIDIA EGL container used by this branch, see
[`docker/README.md`](docker/README.md). The `docker/fav` helper provides a
ready-to-use shell, ROS build command, full environment doctor, and image
checkpoint command.

You need to install [ROS2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html), and it is recommended to use [Anaconda](https://www.anaconda.com/) or [Miniconda](https://docs.conda.io/en/latest/miniconda.html) to manage your Python environment.

### 1. Prerequisites

#### 1.1 System Dependencies
``` bash
sudo apt update
sudo apt-get install libarmadillo-dev libompl-dev
sudo apt install ros-jazzy-desktop ros-jazzy-cv-bridge ros-jazzy-pcl-conversions \
    ros-jazzy-message-filters ros-jazzy-tf2-ros ros-jazzy-tf2-geometry-msgs \
    ros-jazzy-visualization-msgs ros-jazzy-nav-msgs
```

#### 1.2 Offline semantic priors (optional)
> The precomputed priors in `llm/answers` let you skip Ollama. Qwen visual verification uses a separate service.

ollama
``` bash
curl -fsSL https://ollama.com/install.sh | sh
ollama pull qwen3:8b
```

#### 1.3 External Code Dependencies
```bash
git clone git@github.com:WongKinYiu/yolov7.git # yolov7
git clone https://github.com/IDEA-Research/GroundingDINO.git # GroundingDINO
```

> **Note**: GroundingDINO's CUDA extension may need rebuilding for PyTorch 2.10+. If you see `NameError: name '_C' is not defined`, edit `groundingdino/models/GroundingDINO/csrc/MsDeformAttn/ms_deform_attn_cuda.cu` and replace `value.type()` with `value.scalar_type()`, then reinstall with:
> ```bash
> cd GroundingDINO && CUDA_HOME=/usr/local/cuda pip install --no-build-isolation -e .
> ```

#### 1.4 Model Weights Download

Download the following model weights and place them in the `data/` directory:
- `mobile_sam.pt`: https://github.com/ChaoningZhang/MobileSAM/tree/master/weights/mobile_sam.pt
- `groundingdino_swint_ogc.pth`:
  ```bash
  wget -O data/groundingdino_swint_ogc.pth https://github.com/IDEA-Research/GroundingDINO/releases/download/v0.1.0-alpha/groundingdino_swint_ogc.pth
  ```
- `yolov7-e6e.pt`:
  ```bash
  wget -O data/yolov7-e6e.pt https://github.com/WongKinYiu/yolov7/releases/download/v0.1/yolov7-e6e.pt
  ```


### 2. Setup Python Environment

#### 2.1 Create Conda Environment
``` bash
conda env create -f fav_environment.yaml -y
conda activate fav_ros2
```

#### 2.2 PyTorch
``` bash
# You can use 'nvcc --version' to check your CUDA version.
# CUDA 12.8
pip install torch torchvision torchaudio --index-url https://download.pytorch.org/whl/cu128
# CUDA 12.4
pip install torch torchvision torchaudio --index-url https://download.pytorch.org/whl/cu124
```

#### 2.3 Habitat Simulator
> We recommend using habitat-lab v0.3.1
``` bash
# habitat-lab v0.3.1
git clone https://github.com/facebookresearch/habitat-lab.git
cd habitat-lab; git checkout tags/v0.3.1;
pip install -e habitat-lab

# habitat-baselines v0.3.1
pip install -e habitat-baselines
```

#### 2.4 tf_transformations
``` bash
pip install tf-transformations
```
> This installs the `tf_transformations` Python package (which depends on `transforms3d`) providing the same API as ROS1's `tf.transformations`.

#### 2.5 Others
``` bash
pip install salesforce-lavis==1.0.2
pip install -e .
```

## Datasets Download
> Official Reference: https://github.com/facebookresearch/habitat-lab/blob/main/DATASETS.md

### Scene Datasets
**Note:** Both HM3D and MP3D scene datasets require applying for official permission first. Please refer to the [original ApexNav README](https://github.com/Robotics-STAR-Lab/ApexNav#-datasets-download) for detailed download instructions.

### Task Datasets
``` bash
# Create necessary directory structure
mkdir -p data/datasets/objectnav/hm3d
mkdir -p data/datasets/objectnav/mp3d

# HM3D-v0.1
wget -O data/datasets/objectnav/hm3d/v1.zip https://dl.fbaipublicfiles.com/habitat/data/datasets/objectnav/hm3d/v1/objectnav_hm3d_v1.zip
unzip data/datasets/objectnav/hm3d/v1.zip -d data/datasets/objectnav/hm3d && mv data/datasets/objectnav/hm3d/objectnav_hm3d_v1 data/datasets/objectnav/hm3d/v1 && rm data/datasets/objectnav/hm3d/v1.zip

# HM3D-v0.2
wget -O data/datasets/objectnav/hm3d/v2.zip https://dl.fbaipublicfiles.com/habitat/data/datasets/objectnav/hm3d/v2/objectnav_hm3d_v2.zip
unzip data/datasets/objectnav/hm3d/v2.zip -d data/datasets/objectnav/hm3d && mv data/datasets/objectnav/hm3d/objectnav_hm3d_v2 data/datasets/objectnav/hm3d/v2 && rm data/datasets/objectnav/hm3d/v2.zip

# MP3D
wget -O data/datasets/objectnav/mp3d/v1.zip https://dl.fbaipublicfiles.com/habitat/data/datasets/objectnav/m3d/v1/objectnav_mp3d_v1.zip
unzip data/datasets/objectnav/mp3d/v1.zip -d data/datasets/objectnav/mp3d/v1 && rm data/datasets/objectnav/mp3d/v1.zip
```

## Usage
> All following commands should be run in the conda environment with ROS2 sourced:
> ```bash
> conda activate fav_ros2
> source /opt/ros/jazzy/setup.bash
> source install/setup.bash
> ```

### ROS2 Build
``` bash
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

### Run VLMs Servers
The current laptop deployment uses all four local services; see
[`docker/README.md`](docker/README.md#all-local-vision-services-current-deployment)
for the measured memory limits and startup commands. Individual services can
also use remote endpoints configured in `config/vlm.env`; validate them with
`docker/fav vlm-check` before evaluation.

Each command should be run in a separate terminal.
``` bash
python -m vlm.detector.grounding_dino --port 12181
python -m vlm.itm.blip2itm --port 12182
python -m vlm.segmentor.sam --port 12183
python -m vlm.detector.yolov7 --port 12184
```

### Launch Visualization and Main Algorithm (Discrete Action Mode)
Each command should be run in a separate terminal.
```bash
ros2 launch exploration_manager rviz.launch.py        # RViz2 visualization
ros2 launch exploration_manager exploration.launch.py  # FAV main algorithm
```

### Evaluate Datasets in Habitat
```bash
# Choose one dataset to evaluate
python habitat_evaluation.py --dataset hm3dv1
python habitat_evaluation.py --dataset hm3dv2  # default
python habitat_evaluation.py --dataset mp3d

# Evaluate on one specific episode
python habitat_evaluation.py --dataset hm3dv2 test_epi_num=10

# Generate evaluation videos
python habitat_evaluation.py --dataset hm3dv2 need_video=true
```

### Keyboard Control in Habitat
```bash
python habitat_manual_control.py --dataset hm3dv1              # Default episode_id = 0
python habitat_manual_control.py --dataset hm3dv1 test_epi_num=10  # episode_id = 10
```

### Habitat deployment example
If you want to run the real-world test example inside the Habitat simulator, please refer to the [Real World README](./real_world_test_example/README.md) for more details.

### Trajectory Mode (Velocity Control)
For the original trajectory planning and MPC example in Habitat:
```bash
# Terminal 1: RViz visualization (trajectory version)
ros2 launch exploration_manager rviz_traj.launch.py

# Terminal 2: FAV main algorithm (trajectory version)
ros2 launch exploration_manager exploration_traj.launch.py

# Terminal 3: Habitat simulator with velocity control
python habitat_vel_control.py
```
> In this mode, use RViz's **"2D Goal Pose"** tool to manually trigger autonomous exploration.
> For the Tracer Mini, follow the [physical navigation guide](real_world_test_example/NAVIGATION_SESSION.zh-CN.md).

<p align="center" style="font-size: 1.0em;">
  <img src="assets/auto_search.gif" alt="ApexNav trajectory planning in Habitat" width="80%">
  <br>
  <em>
    Trajectory Planning and MPC Control in Real-world Deployment Example in Habitat Simulator.
  </em>
</p>

</details>

## License

This repository is a derivative work of [ApexNav](https://github.com/Robotics-STAR-Lab/ApexNav), licensed under the [GNU General Public License v3.0](./LICENSE). The original code and algorithm were developed by:

> Mingjie Zhang, Yuheng Du, Chengkai Wu, Jinni Zhou, Zhenchao Qi, Jun Ma, Boyu Zhou
> **Robotics-STAR Lab** — HKUST(GZ) & SUSTech

FAV extends the [community ROS 2 Jazzy port by romaster93](https://github.com/romaster93/ApexNav_ROS2_wrapper) with object verification, active observation and Tracer Mini deployment. See the design notes for the boundary between upstream work and local changes.

## Acknowledgment

- **[ApexNav](https://github.com/Robotics-STAR-Lab/ApexNav)**: The original ROS1 implementation by Robotics-STAR Lab.
- **[VLFM](https://github.com/bdaiinstitute/vlfm)**: For the concept of Vision-Language Frontier Maps.
- **[FUEL](https://github.com/HKUST-Aerial-Robotics/FUEL)**: For the TSP-based efficient frontier exploration framework.

The original ApexNav [project page](https://robotics-star.com/ApexNav), [IEEE paper](https://ieeexplore.ieee.org/document/11150727), [preprint](https://arxiv.org/abs/2504.14478) and [plant navigation demo](assets/video_plant.gif) describe the upstream method.

## Citation

```bibtex
@ARTICLE{zhang2025apexnav,
  author={Zhang, Mingjie and Du, Yuheng and Wu, Chengkai and Zhou, Jinni and Qi, Zhenchao and Ma, Jun and Zhou, Boyu},
  journal={IEEE Robotics and Automation Letters},
  title={ApexNAV: An Adaptive Exploration Strategy for Zero-Shot Object Navigation With Target-Centric Semantic Fusion},
  year={2025},
  volume={10},
  number={11},
  pages={11530-11537},
  keywords={Semantics;Navigation;Training;Robustness;Detectors;Noise measurement;Geometry;Three-dimensional displays;Object recognition;Faces;Search and rescue robots;vision-based navigation;autonomous agents},
  doi={10.1109/LRA.2025.3606388}}
```
