# 本机DINO/SAM的CPU恢复验证

本轮在`codex/tracer-mini-migration`，基于`f6d9f77`；无Habitat episode/seed，
不启动相机、激光或底盘。实机5°验证及原始来源见
[观测定位记录](2026-12-08-tracer-observation-localization.zh-CN.md)。

## 故障与处置

保存帧脚本首次缺少PYTHONPATH，在导入阶段退出，未请求模型；补齐后，既有GPU DINO
返回HTTP500，日志为CUDA unspecified launch failure。健康接口仍返回ready，说明
HTTP健康不等于计算可用。容器新进程报告No CUDA GPUs are available，NVML为Unknown Error；
主机NVML仍能查询显卡，但独立`cuInit`返回999/CUDA_ERROR_UNKNOWN。没有据此断言具体根因。

只通过项目runtime停止已核验归属的DINO/SAM（容器PID38/69）；无运行中的评测或机器人任务。
释放旧上下文后主机cuInit仍失败；未更改系统/Docker权限、驱动或重启电脑，GPU故障未修复。
改用相同本地模型权重在CPU处理保存帧，禁用模型下载，不调用云端。

为恢复既有HTTP接口，DINO/SAM增加显式`--device cpu/cuda`，runtime仅对这两项服务
支持该参数。DINO将指定设备同时传入load_model和predict，修正此前predict隐含cuda的路径。
默认DINO仍cuda、SAM仍自动选择，未修改模型、阈值或图像预处理。
已运行服务与显式设备不一致或来源不明时拒绝复用，不自动替换或停止该进程。

## 验证与实际状态

- 4项runtime单元测试通过：新设备参数/所有权记录、已运行设备不符拒绝、
  原默认行为保持、其他模型/非法设备在启动前拒绝。
- 已恢复127.0.0.1:12181/12183的CPU DINO/SAM，runtime记录`device=cpu`，
  由原有所有权及启动时间机制管理。当前GPU推理未重新通过，不把CPU恢复写成GPU修复。
- 用旧静止搜寻001的冻结阳性样本，通过实际HTTP完成DINO+SAM，耗时3.409秒：
  1个候选、分数0.498343（旧GPU结果约0.498396）、mask8204像素，深度有效率100%，
  投影2735点，与旧分割像素数相同。这证明CPU链路工作，不是当前场景目标确认。
  来源为`model-cpu-validation-001.source.json`，记录基准SHA及测试前修改文件的实际摘要；
  原始输出在`experiment_notes/tracer-mini-bringup-20261207/model-cpu-validation-001/`。
- 当前末帧的直接CPU分析保留为`backpack-after-laser-turn-002-cpu/`和
  `backpack-after-laser-turn-002-cpu-noun/`：查询black backpack/backpack、固定阈值0.4/0.25，
  两者均0候选。没有降低门槛，没有把旧阳性样本当当前观测，没有上传新图片或调用Qwen。
  这些旧脚本副本/输入/计算设备信息保留同级source清单，未提交图像、日志或权重。

这一处置保持本地感知接口可用；CPU耗时需计入后续任务调度。环境建图和停车检查必须
独立运行，不能等待目标模型的同步结果才更新障碍。完整目标导航仍未完成。
