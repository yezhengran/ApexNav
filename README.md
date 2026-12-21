<div align="center">
  <h1>FAV · 候选物核验实验</h1>
  <p><strong>追踪每张裁剪图的来源，分析语义核验如何影响导航决策。</strong></p>
  <p>Habitat · HM3Dv2 · ROS 2 Jazzy · 固定 50 回合配对实验</p>
</div>

[Tracer Mini 实机](https://github.com/yezhengran/FAV/tree/tracer-mini-migration) · [目标导航仿真](https://github.com/yezhengran/FAV/tree/objectnav-annular-top5) · **早期核验实验** · [版权与代码来源](NOTICE.md)

本分支保存 FAV 早期的候选物核验实现与配对实验。完整的 Top 5 语义记忆、自适应视角观测及三类评测见[仿真主分支](https://github.com/yezhengran/FAV/tree/objectnav-annular-top5)。

## 研究问题

当规划器准备靠近一个候选物时，能否追溯它对应的图像，并利用视觉语言模型检查这次判断？

- [证据关联](vlm/linked_review.py)把候选物与同一物体簇的裁剪图关联起来，保留来源与观测时刻。
- [Qwen 核验](vlm/qwen_review.py)按触发条件返回确认、否定或不确定，对每个候选物最多调用两次。预算账本记录调用开销。
- `selected_review / linked_stop_preserve` 在已有探索机制上增加复核。对已具备高置信停车资格的物体，证据不足时保留原资格，明确否定时只撤销当前候选。

## 固定回合对照

两组均使用 HM3Dv2 相同的前 50 个回合，顺序一致，种子为 100，每回合最多 500 步。

| 配置 | 成功数 | 成功率 | SPL | SoftSPL |
| --- | ---: | ---: | ---: | ---: |
| ApexNav 基线 | 38/50 | 76% | 41.80% | 44.91% |
| 加入 Qwen 复核 | 42/50 | 84% | 46.49% | 47.60% |

两组相差 4 个成功回合。由于 50 对中有 49 对在首次复核前就发生了动作分歧，且只覆盖两个场景，这个结果仅反映两套流程在该子集上的表现，无法单独量化 Qwen 的作用。

[配对结果、失败分析及运行来源](docs/experiments/2026-11-10-qwen-paired50.zh-CN.md) · [环境与数据](docker/README.md) · [历史交接](docs/OBJECTNAV_HANDOFF.zh-CN.md) · [协作说明](AGENTS.md)

## 获取该版本

```bash
git clone --branch objectnav-review-evidence-fix https://github.com/yezhengran/FAV.git FAV-review
cd FAV-review
```

仿真环境沿用 `docker/apexnav` 和容器路径 `/workspace/ApexNav`。运行云端核验会发送候选图并产生费用。请单独配置本地凭据与预算，保留历史记录供对照。

<details>
<summary>展开查看上游 ROS 2 环境安装、数据下载与基础仿真示例</summary>

下方保留社区移植版的原生安装流程与基础示例。FAV 实验环境以本分支 [Docker 指南](docker/README.md) 为准。

## Installation
> Tested on Ubuntu 24.04 with ROS2 Jazzy and Python 3.12

For the reproducible NVIDIA EGL container used by this branch, see
[`docker/README.md`](docker/README.md). The `docker/apexnav` helper provides a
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

#### 1.2 LLM (Optional)
> You can skip LLM configuration and directly use our pre-generated LLM output results in `llm/answers`.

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

#### 2.1 Repository
Use the FAV checkout from the instructions above. Run the following commands from its root directory.

#### 2.2 Create Conda Environment
``` bash
conda env create -f apexnav_environment.yaml -y
conda activate apexnav_ros2
```

#### 2.3 Pytorch
``` bash
# You can use 'nvcc --version' to check your CUDA version.
# CUDA 12.8
pip install torch torchvision torchaudio --index-url https://download.pytorch.org/whl/cu128
# CUDA 12.4
pip install torch torchvision torchaudio --index-url https://download.pytorch.org/whl/cu124
```

#### 2.4 Habitat Simulator
> We recommend using habitat-lab v0.3.1
``` bash
# habitat-lab v0.3.1
git clone https://github.com/facebookresearch/habitat-lab.git
cd habitat-lab && git checkout tags/v0.3.1
pip install -e habitat-lab

# habitat-baselines v0.3.1
pip install -e habitat-baselines
cd ..
```

#### 2.5 tf_transformations
``` bash
pip install tf-transformations
```
> This installs the `tf_transformations` Python package (which depends on `transforms3d`) providing the same API as ROS1's `tf.transformations`.

#### 2.6 Others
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
> conda activate apexnav_ros2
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
`docker/apexnav vlm-check` before evaluation.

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
ros2 launch exploration_manager exploration.launch.py  # ApexNav main algorithm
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

### Real-world Deployment Example
If you want to run the real-world test example inside the Habitat simulator, please refer to the [Real World README](./real_world_test_example/README.md) for more details.

### Trajectory Mode (Velocity Control)
For trajectory planning with MPC control (used in real-world deployment testing):
```bash
# Terminal 1: RViz visualization (trajectory version)
ros2 launch exploration_manager rviz_traj.launch.py

# Terminal 2: ApexNav main algorithm (trajectory version)
ros2 launch exploration_manager exploration_traj.launch.py

# Terminal 3: Habitat simulator with velocity control
python habitat_vel_control.py
```
> In this mode, use RViz's **"2D Goal Pose"** tool to manually trigger autonomous exploration.
> For detailed real-world deployment instructions, see the [Real World README](./real_world_test_example/README.md).

<p align="center" style="font-size: 1.0em;">
  <img src="assets/auto_search.gif" alt="ApexNav trajectory planning in Habitat" width="80%">
  <br>
  <em>
    Upstream ApexNav example of trajectory planning and MPC control in Habitat.
  </em>
</p>

</details>

## 代码来源、版权与引用

FAV 基于 Robotics-STAR Lab 的 [ApexNav](https://github.com/Robotics-STAR-Lab/ApexNav) 和 romaster93 的 [ROS 2 Jazzy 社区移植版](https://github.com/romaster93/ApexNav_ROS2_wrapper) 开发。FAV 新增代码和文档 © 2026 yezhengran 及相应贡献者。原作者与第三方保留各自作品的权利。

项目沿用 [GNU GPLv3](LICENSE)。**随附的 [LKH 求解器](src/planner/utils/lkh_mtsp_solver/LKH/README.txt) 另有研究用途说明**。引用、修改或再分发前请查阅 [代码来源、第三方许可与免责声明](NOTICE.md)。

如使用本分支的实验结果，请标注 [FAV](https://github.com/yezhengran/FAV) 和对应提交 SHA。ApexNav 的[项目主页](https://robotics-star.com/ApexNav)、[论文](https://ieeexplore.ieee.org/document/11150727)、[预印本](https://arxiv.org/abs/2504.14478)及[盆栽导航演示](assets/video_plant.gif)均来自上游。原论文引用如下。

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
