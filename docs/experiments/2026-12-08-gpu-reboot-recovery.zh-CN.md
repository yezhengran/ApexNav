# 实机迁移前的 GPU 故障诊断与重启恢复

分支 `codex/tracer-mini-migration`，诊断基准 `5ebfc50`。本次无 Habitat
episode/seed，不启动传感器或底盘，不上传图像。当前状态：**诊断完成，待操作者保存工作并重启；
GPU 恢复尚未验收**。前一阶段的同权重 CPU 推理验证见
[CPU 恢复记录](2026-12-08-local-model-cpu-recovery.zh-CN.md)。

## 故障证据

- 主机 RTX 4060 Laptop / NVIDIA 580.178.04，`nvidia-smi -q` 明确报告
  `GPU Recovery Action : Reboot`；独立进程 `cuInit(0)` 返回
  `999 / CUDA_ERROR_UNKNOWN`。显卡监控正常不等于 CUDA 可用。
- 内核日志：12 月 7 日 22:01 休眠恢复后出现 Xid 31（MMU fault），紧接着
  Xid 154 指定 `Node Reboot Required`；12 月 8 日 16:19 的原 GPU DINO
  进程再次触发 Xid 31。时间上与休眠恢复相关，尚未证明具体驱动缺陷或硬件损坏。
- 关闭原 GPU 模型进程后仍无法初始化 CUDA，因此不是单纯旧 Python 进程异常。
  NVIDIA 显卡同时承担 Xorg/GNOME 桌面显示，不执行在线 GPU reset 或卸载显示驱动。
- 当前 `nvidia-suspend/resume/hibernate` 服务已启用；
  `PreserveVideoMemoryAllocations=0`。这些是诊断信息，尚未改变休眠、驱动或系统权限配置。

[NVIDIA 官方恢复说明](https://docs.nvidia.com/deploy/nvidia-smi/#gpu-recovery-action)
要求对 `Reboot` 状态重启操作系统，不能仅重启应用；普通系统重启即可，无须断电重启。
本次先执行驱动要求的恢复动作，再验证，避免在证据不足时安装或升级驱动。

本机原件：`experiment_notes/tracer-mini-bringup-20261207/gpu-recovery-001/before-reboot.json`，
SHA256 `7bb00d64ba0359e502326fc4f296b02c5a3922fc662ea63951a0d856b449472a`。
记录时间、源码 SHA、boot ID、CUDA 返回值、筛选内核事件、GPU 状态及 CAN 计数。
原件不提交。采样时 CAN TX 仍为 552，错误/丢包为 0；未运行导航或实机采集进程。

## 恢复操作与验收顺序

1. 操作者保存其他桌面工作，通过系统菜单重启电脑，重新打开本对话。
   重启会中断当前桌面会话，不能在操作者未准备时自动执行。
2. 核对新的 boot ID、当前 `nvidia-smi -q` recovery action、内核 Xid 和主机
   `cuInit(0)`。必须确认故障解除，不能把旧启动期间的历史 Xid 当成新故障。
3. 容器 `apexnav-jazzy-egl` 的 restart policy 为 `no`，入口为 ROS 环境加
   `sleep infinity`。检查实际进程后，若已停止，显式 `docker start apexnav-jazzy-egl`；
   此入口不会启动传感器、导航或底盘。再检查容器 NVML 与 CUDA。
4. 在容器的 `/opt/apexnav_venv/bin/python` 内执行真实 CUDA 张量分配、矩阵乘法、
   `torch.cuda.synchronize()` 和数值断言。使用外部超时，不以 `is_available()` 代替计算验收。
5. 确认 runtime 所有权和实际存活进程；显式停止仍存活的 CPU DINO/SAM 后，
   用 `docker/runtime.py start --service dino --device cuda` 和 SAM 对应命令启动。
   禁用模型下载、只绑定 localhost；不更换权重或降低检测阈值。
6. 用已经保存的静止搜寻 001 阳性样本通过真实 HTTP 完成 DINO + SAM，另存新结果。
   核对候选、分数、mask、延迟和模型设备；健康接口 HTTP 200 不作为推理验收。
   该旧样本只用于计算链路验证，不能当作当前机器人看到的目标。
7. 复查模型推理后没有新 Xid，记录 GPU 恢复结果并提交。

重启后还须重新枚举 CAN、D435i 和 Hokuyo 权限/接口。此前所有实机运动授权已消耗；
任何新采集或运动仍逐次说明内容并等待设备放稳。实验期间保持电脑唤醒；若要采用临时
休眠抑制，应与当前实验进程生命周期绑定，不永久更改桌面电源策略。

## 完整目标导航的后续边界

目标仍为“桌子上的书包”，尚未完成一次完整目标导航。GPU 验收后优先将雷达/RGB-D
环境位姿接入建图和运动闭环；CAN 仅承担执行反馈与异常检查。现有旧 ROS 传感器入口仍
使用底盘积分，不能把它当成已完成的环境定位。当前保存帧中目标只露出画面边缘，本地
识别无候选，需在新的准备确认后取得完整观测。随后检查碰撞地图、路线和失联停车，
再进行完整目标任务。新图像没有云端上传授权。
