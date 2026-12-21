<div align="center">
  <h1>FAV · 目标导航仿真</h1>
  <p><strong>让机器人记住它见过的物体，判断何时值得换个角度再看。</strong></p>
  <p>Habitat · HM3Dv2 · ROS 2 Jazzy · Q8-C2-semantic-v2</p>
</div>

[Tracer Mini 实机](https://github.com/yezhengran/FAV/tree/tracer-mini-migration) · **目标导航仿真** · [早期核验实验](https://github.com/yezhengran/FAV/tree/objectnav-review-evidence-fix) · [版权与代码来源](NOTICE.md)

给定一个目标类别和一张空白地图，智能体从第一视角的 RGB-D 图像中发现候选物。它可以继续探索未知区域，也可以走到另一个位置看清同一个物体，再决定靠近哪个目标。本分支用于仿真评测，保留了 ApexNav 基线和 FAV 的可选实验配置。

[设计与模块维护](docs/OBJECTNAV_DESIGN.zh-CN.md) · [实验总结](docs/EXPERIMENT_SUMMARY.zh-CN.md) · [环境配置](docker/README.md) · [测试入口](tests/README.md)

## 三项核心设计

### 1. 语义记忆 · 同一个物体的三种置信度

例如，沙发只露出一角时，一张图很难判断类别。地图把不同视角的掩码、裁剪图和拍摄位姿关联到同一个物体 ID，保留最多 5 张合格的候选图。三种信号分别用于积累观测、选图和语义核验。

| 信号 | 来源 | 在决策中的作用 |
| --- | --- | --- |
| 融合置信度 | 地图按观测点数加权融合多帧结果 | 达到原有类别门槛时可以触发首轮核验 |
| Crop 置信度 | 单张裁剪图对应的检测分数 | 对同一物体的候选图排序。最佳合格图分数严格大于 0.70 时，也能触发首轮核验 |
| Qwen 置信度 | 模型返回的目标匹配度 | 配合图像质量与类别判断，记录确认、否定或不确定。盆栽在质量合格且未明确否定时以 0.60 为确认门槛 |

首轮只发最佳单图。多个物体需要比较时，每个物体取一张代表图，每组最多 5 个物体。比较结果只影响访问顺序，保留各自的类别核验记录。

[物体融合](src/planner/plan_env/src/object_map2d.cpp) · [触发与比较](vlm/choice_review.py) · [类别核验](vlm/annular_review.py) · [候选排序](src/planner/plan_env/include/plan_env/review_rank.h)

### 2. 自适应视角观测 · 决定何时看、去哪里看

1. **判断是否补看。** 首轮结果不确定时，结合剩余步数和其他已确认目标的可达性，决定是否值得绕行。仿真每回合最多 500 步，从第 400 步起停止发起新的观测绕行。
2. **选择能看清目标的视点。** 利用深度和掩码估计物体范围，结合固定相机俯仰、安装高度和视场角计算观测距离。在目标周围的环带上筛选 2–3 个可见、可达的视点。
3. **主路线不可用时换角度。** 如果出发前就找不到合适的路线，可沿最佳图拍摄位姿附近的短弧再搜索一次，允许只使用一个合格视点。
4. **按当前证据复核。** 补拍后重新排序，从当时的 Top 5 中选取 1–5 张图联合判断。新图同样需要通过筛选。每个物体最多进行两次完整类别核验。

[成像几何](vlm/framing_review.py) · [环带视点规划](src/planner/exploration_manager/include/exploration_manager/active_view.h) · [备用视点](vlm/crop_pose_review.py)

### 3. 分层架构 · 小脑执行，大脑按需核验

```mermaid
flowchart TD
    A["Habitat · RGB-D 与位姿"] --> B["小脑 · 本地检测、分割、场景匹配"]
    A --> C["ROS 2 · 占据地图和探索前沿"]
    B --> D["语义记忆 · 物体 ID、融合分数、Top 5"]
    D -->|达到核验条件| E["大脑 · Qwen 核验和候选比较"]
    E -->|语义判断| D
    D --> F["选择探索前沿、补充视点或靠近目标"]
    C --> F
    F --> G["地图规划与离散动作执行"]
    G -->|下一步观测| A
```

**小脑**使用 YOLOv7 或 Grounding DINO 检测物体，MobileSAM 提取掩码，BLIP-2 评估场景与文本的匹配程度。ROS 2 负责建图、规划与动作执行。**大脑**只在需要核验或比较候选物时调用 Qwen，减少逐帧调用大模型的开销。

仿真使用 `step_sync` 对齐动作、观测和地图回执。视点规划根据已观测的几何信息计算，不读取目标真值坐标。实机的独立控制循环见[实机分支](https://github.com/yezhengran/FAV/tree/tracer-mini-migration)。

[动作与观测同步](habitat2ros/observation_barrier.py) · [探索状态机](src/planner/exploration_manager/src/exploration_fsm.cpp)

## HM3Dv2 验证结果

固定种子 100，每回合最多 500 步。下表只比较相同的 **487 个回合**，目标为床、沙发和电视。SR 为成功率，SPL 衡量兼顾路径长度的成功率，FP 采用评测器的误报标签。

| 配置 | 成功数 | SR | SPL | SoftSPL | FP |
| --- | ---: | ---: | ---: | ---: | ---: |
| Q2 同步复查基准 | 369 | 75.77% | 39.73% | 41.79% | 59 |
| semantic-v1 | 381 | 78.23% | 39.80% | 41.42% | 79 |
| **Q8-C2-semantic-v2** | **385** | **79.06%** | **39.93%** | **41.30%** | **75** |

与 v1 相比，床多成功 7 例，沙发持平，电视少成功 3 例。总体净增 4 例，SoftSPL 略有下降。各模块的独立收益仍需分别做消融实验。

**混合结果为 772/1000（77.20%）。** 其中 385 例成功来自本次 487 例重测，另外 387 例成功来自沿用 v1 的椅子、盆栽和马桶共 513 例。v2 实际重测范围为上述三类 487 例。

[逐类结果与失败案例](docs/experiments/2026-11-17-qwen-semantic-v2-triclass487.zh-CN.md) · [完整比较与结果来源](docs/EXPERIMENT_SUMMARY.zh-CN.md)

## 复现入口

```bash
git clone --branch objectnav-annular-top5 https://github.com/yezhengran/FAV.git FAV-sim
cd FAV-sim
```

1. 按 [Docker 指南](docker/README.md) 准备 ROS 2 Jazzy、Habitat、数据与模型。仿真分支沿用 `docker/apexnav` 和容器内路径 `/workspace/ApexNav`，请确认挂载的是刚克隆的目录。
2. 在配置好的容器项目根目录运行 `python tests/run.py unit` 可检查离线逻辑。[测试说明](tests/README.md) 另列出 C++ 与 ROS 集成测试。
3. 默认批处理配置为基线。要检查最终方案的参数，请先将 `QWEN_LEDGER` 设为本地已有的预算账本路径，文件需位于当前仓库内。下方命令只生成单例运行配置，不启动评测、不调用云端模型。

```bash
python docker/run_batch.py hm3dv2 \
  --episodes 1 --episode-index 0 --seed 100 --max-steps 500 \
  --method selected_review --review-backend qwen --review-profile linked_choice \
  --step-sync --uncertain-after-steps 400 \
  --qwen-prompt-policy semantic_guard_v2 --qwen-choice-id-policy image_order_v1 \
  --crop-pose-fallback --crop-pose-single-view --choice-no-frontier \
  --qwen-budget-ledger "$QWEN_LEDGER" --failure-videos --dry-run
```

实际使用 Qwen 时会发送选中的候选图并产生费用。密钥仅放在本地忽略的 `config/vlm.env` 中。复现实验请记录源代码版本、回合清单、配置和独立输出目录，具体见[实验指令](docker/experiment_commands.zh-CN.md)与[协作说明](AGENTS.md)。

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
