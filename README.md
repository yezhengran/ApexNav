<div align="center">
  <h1>FAV · 目标导航仿真</h1>
  <p><strong>让机器人记住它见过的物体，判断何时值得换个角度再看。</strong></p>
  <p>Habitat · HM3Dv2 · ROS 2 Jazzy</p>
</div>

[Tracer Mini 实机](https://github.com/yezhengran/FAV/tree/tracer-mini-migration) · **目标导航仿真** · [早期核验实验](https://github.com/yezhengran/FAV/tree/objectnav-review-evidence-fix)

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

HM3Dv2 验证集评测覆盖 6 类目标。FAV 在 1000 个回合中成功完成 772 个，**成功率 77.20%，平均每回合耗时 67.78 秒**。随机种子为 100，每回合最多 500 步。

| 目标 | 成功数 / 回合数 | SR | SPL | SoftSPL | FP | 平均每回合耗时 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| **全部** | 772/1000 | 77.20% | 37.58% | 39.56% | 155 | 67.78 秒 |
| 床 | 150/165 | 90.91% | 49.65% | 49.01% | 14 | 46.41 秒 |
| 椅子 | 168/195 | 86.15% | 38.75% | 40.17% | 19 | 51.36 秒 |
| 沙发 | 151/187 | 80.75% | 40.40% | 41.89% | 25 | 57.96 秒 |
| 盆栽 | 84/152 | 55.26% | 22.11% | 27.34% | 34 | 92.03 秒 |
| 马桶 | 135/166 | 81.33% | 43.48% | 44.95% | 27 | 57.08 秒 |
| 电视 | 84/135 | 62.22% | 27.38% | 31.05% | 36 | 117.08 秒 |

SR 表示成功率，SPL 按路径长度加权，SoftSPL 进一步计入未到达时的距离改善。FP 为评测器标记的误报回合数。

耗时按每个回合（episode）的 `elapsed_seconds` 计算。总体均值包含全部 1000 个回合，成功和失败均计入。计时从环境重置前开始，覆盖导航、模型调用和回合末的视频处理，不含进程启动和批次间等待。

<details>
<summary>查看相同 1000 个回合上的版本对照</summary>

| 配置 | 成功数 / 回合数 | SR | SPL | SoftSPL | FP | 平均每回合耗时 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Q2 同步复查基准 | 757/1000 | 75.70% | 37.55% | 39.84% | 111 | 67.88 秒 |
| semantic-v1 | 768/1000 | 76.80% | 37.52% | 39.62% | 159 | 67.01 秒 |
| **FAV** | 772/1000 | 77.20% | 37.58% | 39.56% | 155 | 67.78 秒 |

不同批次的模型服务延迟和运行负载会影响耗时。

</details>

各类别的配置、候选编号规则与评测记录见[实验总结](docs/EXPERIMENT_SUMMARY.zh-CN.md)。

## 复现入口

```bash
git clone --branch objectnav-annular-top5 https://github.com/yezhengran/FAV.git FAV-sim
cd FAV-sim
```

1. 按 [Docker 指南](docker/README.md) 准备 ROS 2 Jazzy、Habitat、数据与模型。仿真分支沿用 `docker/apexnav` 和容器内路径 `/workspace/ApexNav`，请确认挂载的是刚克隆的目录。
2. 在配置好的容器项目根目录运行 `python tests/run.py unit` 可检查离线逻辑。[测试说明](tests/README.md) 另列出 C++ 与 ROS 集成测试。
3. 默认批处理配置为基线。要检查 `Q8-C2-semantic-v2` 的参数，请先将 `QWEN_LEDGER` 设为本地已有的预算账本路径，文件需位于当前仓库内。下方命令只生成单例运行配置，不启动评测、不调用云端模型。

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
