# FAV · 代码来源与版权声明

[**FAV**](https://github.com/yezhengran/FAV) 是由 [@yezhengran](https://github.com/yezhengran) 维护的个人目标导航研究项目。项目在 ApexNav 及其 ROS 2 社区移植版的基础上继续开发，独立维护。本项目的实验结果和结论由 FAV 维护者负责。

## 作者与贡献范围

| 来源 | 贡献 |
| --- | --- |
| [ApexNav](https://github.com/Robotics-STAR-Lab/ApexNav) · Robotics-STAR Lab（HKUST(GZ) 与 SUSTech） | 原始 ROS 1 系统、目标中心语义融合、自适应探索、地图及路径规划。论文作者为 Mingjie Zhang、Yuheng Du、Chengkai Wu、Jinni Zhou、Zhenchao Qi、Jun Ma 和 Boyu Zhou。 |
| [ApexNav ROS 2 Wrapper](https://github.com/romaster93/ApexNav_ROS2_wrapper) · romaster93 及社区贡献者 | ROS 2 Jazzy 适配，包括构建、通信接口、启动文件与执行器。 |
| [FAV · objectnav-review-evidence-fix](https://github.com/yezhengran/FAV/tree/objectnav-review-evidence-fix) | 早期候选物图像证据关联、预算约束下的 Qwen 复核及固定 50 回合配对实验分析。 |

**FAV 新增代码和文档 © 2026 yezhengran 及相应贡献者**，各自仅就其原创部分署名。上游源码、图像、演示素材和第三方组件的权利归原权利人所有。具体修改、作者和日期见[本分支提交历史](https://github.com/yezhengran/FAV/commits/objectnav-review-evidence-fix/)。文中的方法改进均以项目基线为参照。

## 许可与随附代码

FAV 对 ApexNav 的衍生代码及本项目新增代码沿用根目录的 [GNU GPL 第 3 版](LICENSE)。请保留原有的版权、许可和修改说明。以下列出部分随附组件的独立声明，使用时还需查看对应源码和授权文件。

| 组件与原始声明 | 使用说明 |
| --- | --- |
| [LKH 求解器](src/planner/utils/lkh_mtsp_solver/LKH/README.txt) | **Keld Helsgaun 的随附说明写明供研究使用，作者保留全部权利。** [ROS 封装清单](src/planner/utils/lkh_mtsp_solver/package.xml) 标注 GPLv3。再分发或商用前，请单独核实求解器的授权范围与许可兼容性。 |
| [Delaunay.c](src/planner/utils/lkh_mtsp_solver/src/Delaunay.c#L513-L534) · [LKH 内的副本](src/planner/utils/lkh_mtsp_solver/LKH/SRC/Delaunay.c#L513-L534) | 其中的代码片段 © 1993 RMIT，作者 Geoff Leach。复制或修改该部分时请保留原声明并注明 RMIT 和作者。 |
| [GPX2](src/planner/utils/lkh_mtsp_solver/src/gpx.c) | R. Tinos 编写，K. Helsgaun 适配 LKH。原文件列有算法出处。 |
| [轨迹管理模块](src/planner/trajectory_manager/package.xml) · [GCOPTER 示例头文件](src/planner/trajectory_manager/include/gcopter/minco.hpp) | 包清单与该头文件标注 MIT。请保留 Zhepei Wang 等作者的版权和许可文本。[sdlp.hpp](src/planner/trajectory_manager/include/gcopter/sdlp.hpp) 另含 Michael E. Hohmeyer 与 Zhepei Wang 的声明。 |
| [backward.hpp](src/planner/exploration_manager/include/exploration_manager/backward.hpp) | © 2013 Google Inc.，引用或复制时保留文件头中的版权和许可声明。 |

## 参考工作与外部资源

- **方法参考** · 沿用上游对 [VLFM](https://github.com/bdaiinstitute/vlfm) 视觉语言前沿地图及 [FUEL](https://github.com/HKUST-Aerial-Robotics/FUEL) 前沿探索规划的致谢。
- **仿真与感知** · 项目按配置使用 [Habitat-Lab](https://github.com/facebookresearch/habitat-lab)、[YOLOv7](https://github.com/WongKinYiu/yolov7)、[Grounding DINO](https://github.com/IDEA-Research/GroundingDINO)、[MobileSAM](https://github.com/ChaoningZhang/MobileSAM) 与 [LAVIS / BLIP-2](https://github.com/salesforce/LAVIS) 等工具和模型。
- **数据与模型服务** · HM3D、MP3D、预训练权重及通过 DashScope 调用的 Qwen 服务各有使用条件。请按各自来源取得授权。启用云端核验可能向服务商发送候选图并产生费用，使用前请确认图像使用权限和预算。

## 引用与免责声明

若研究使用了 FAV 的实现或结果，请记录 [FAV 仓库](https://github.com/yezhengran/FAV)、分支、具体提交 SHA 与实验配置。使用 ApexNav 方法时请引用[原论文](https://doi.org/10.1109/LRA.2025.3606388)，BibTeX 见[下方引用条目](#apexnav-论文)。使用其他第三方工作时请按相应项目的要求引用。

> yezhengran and contributors (2026). *FAV* [Software]. Branch `objectnav-review-evidence-fix`, commit `<SHA>`. https://github.com/yezhengran/FAV

请将 `<SHA>` 替换为实际使用版本的 `git rev-parse HEAD` 输出。

本项目按现状提供，供研究与实验参考。结果受数据、模型版本及运行环境影响。关于担保与责任限制，请参阅 [LICENSE 第 15、16 条](LICENSE)及各组件的原始条款。

## ApexNav 论文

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
