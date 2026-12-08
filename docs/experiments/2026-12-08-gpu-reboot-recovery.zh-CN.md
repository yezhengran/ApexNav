# 实机迁移前的 GPU 故障诊断与重启恢复

分支 `codex/tracer-mini-migration`，诊断基准 `5ebfc50`，重启后验收源码 `1c04792`。
本次无 Habitat episode/seed，不启动传感器或底盘，不上传图像。
当前状态：**用户重启后，主机/容器 CUDA 与 DINO/SAM 实际 GPU 推理均已通过验收**。
前一阶段的同权重 CPU 推理验证见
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

## 重启后实际验收（2026-12-08）

- 新 boot ID 与故障记录不同。主机 `cuInit(0)=0 / CUDA_SUCCESS`、设备数 1，
  `GPU Recovery Action=None`；本次启动至模型推理结束的内核日志没有 NVIDIA Xid。
- 原容器重启后为 stopped，显式启动原入口。容器 NVML 正常，PyTorch
  `2.10.0+cu128` 在 `cuda:0` 完成张量分配、32×32 矩阵乘法、同步和精确数值断言。
- 确认原 CPU runtime 进程均不存在、模型端口未占用后，显式启动
  DINO/SAM `--device cuda`，保留原权重与预处理，启用离线模型缓存，监听
  `127.0.0.1:12181/12183`。实际 CUDA 计算进程为主机 PID 8808/8862，
  对应容器 PID 80/93；推理后分别占用显存 1172/466 MiB，服务保持运行。
- 冻结输入 `outputs/real_world/search-static-20261207-001/input.npz`，查询
  `black backpack`，检测阈值 0.4/文本阈值 0.25。实际 HTTP 检测和分割得到 1 个候选，
  分数 **0.4983960092**，框 `[379,30,475,147]`，mask **8204 像素**，
  深度有效率 100%，投影 2735 点。保存帧处理耗时 **1.4741 秒**，包含 HTTP 和结果落盘，
  不包含模型服务启动；该单次测量不是导航帧率或持续吞吐量指标。
- 与此前 CPU 验证相比，输入哈希、检测框和逐像素 mask 相同，分数相差约
  `5.29e-5`。旧样本验证的是计算链路，不代表当前目标位置或完整描述已重新确认。
- CAN 只枚举，重启后 TX 保持 0；相机仍在 USB 3（5000 Mbps），Hokuyo 串口
  当前普通账号可读写。未打开传感器或 CAN 收包 socket，未复验传感器采集链或运动。

原始输出同在 `experiment_notes/tracer-mini-bringup-20261207/gpu-recovery-001/`：
`cuda-after-reboot.json`、`model-gpu-validation.source.json`（代码/权重/输入哈希）、
`model-gpu-validation-001/`（检测、mask、深度投影、耗时），以及 `after-reboot.json`
（驱动、进程、boot ID、CAN、CPU 对照）。最后一项 SHA256 为
`8e50a99c041b3c4c2cafd44625cc35e58c86ee8feab7d922ac4dabab196ed61d`。
仅提交本记录，不提交图像、权重或原始日志。没有修改驱动版本或系统权限；
本次恢复成功不证明休眠后问题不会复发，后续实验仍需在开始时核对 GPU 实际计算。

## 恢复操作与验收顺序（本次已完成）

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
