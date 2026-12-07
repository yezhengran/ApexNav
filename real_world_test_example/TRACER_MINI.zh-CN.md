# Tracer Mini 实机接入

这是独立的接口验证入口；尚未把 Q8-C2-semantic-v2 接入实机导航。原 Habitat、ROS2 Jazzy 容器与 Qwen 配置保留。

2026-12-07 已实测一次 sudo 安装后的普通用户控制：第二次单次前进左右轮均为 100 mm，停车检查通过，用户确认方向正确且停稳。首次停车窗口问题和完整来源见[实测记录](../docs/experiments/2026-12-07-tracer-mini-bringup.zh-CN.md)。

## 已确认硬件

- AgileX Tracer Mini；CAN_H 接黄线、CAN_L 接蓝线。
- USB-CAN：`1d50:606f`、`gs_usb`、`can0`、500 kbit/s；普通用户已能创建并绑定 SocketCAN socket。
- D435i：`8086:0b3a`、USB 5000M；RGB/深度 640×480、约 30 fps，150 帧采样无跳号或重复。用户后来已调低并固定相机，近处地面覆盖有所改善；名义高度约 1 m 与地面拟合约 0.76 m 不同，安装外参尚未正式标定。已提供[实时预览](RGBD_PREVIEW.zh-CN.md)并完成[书包感知与 10 cm 联合测试](../docs/experiments/2026-12-07-rgbd-backpack-validation.zh-CN.md)。
- 主机 ROS 为 Humble；既有仿真容器仍保留 Jazzy。本入口只用 Python 标准库，不依赖 ROS。

用户随后提供本地 `TRACER MINI用户手册.pdf`（SHA256
`b293532ff18ea4dd2a8591c67dc84f9eab8c5ed24ed0ccd57cdb93eea8c102cc`）。
已逐页核对 §1.2、表3.3/3.4、§6.1：裸底盘长 **427.5 mm**、宽 **416 mm**、
高 **194 mm**、轮距 **269 mm**；空载最高车速 **1.8 m/s**，不是实验采用的速度。
控制周期 20 ms、手册所述通信超时 500 ms；协议上线速度 mm/s、角速度 0.001 rad/s。
表3.3将角速度反馈的高低字节标注与表3.4/MOTOROLA总说明写反；现有实现依据官方
SDK 的大端字段定义。有界实测的左转与停车已获现场确认，精确角度尚无独立测量验收。

用户同意相机高度按 76 cm。初始文件见 `config/tracer_mini_camera_diagnostic.json`，
保留诊断标记，偏航尚未标定。裸底盘尺寸已写入独立
`src/planner/exploration_manager/config/tracer_mini.yaml`，不改仿真参数；笔记本/支架超出外廓时需要扩大。
初始规划限速 0.03 m/s，实机轨迹输出另限角速度 0.1 rad/s，膨胀 0.35 m；
这些配置及更低障碍高度阈值尚待静止地图复核，不等于已经通过自动导航验收。

## 一次输入 sudo，后续普通用户运行

管理员权限只用于配置网络接口。安装下面的固定用途服务后，开机或重新插入**同一只适配器且接口仍叫 can0**时，会自动配置 500 kbit/s、普通模式、禁用 bus-off 自动重启。后续收发 CAN 和本页的测试程序均使用普通用户，无需保存密码或更改 sudoers。

先只读预览匹配的适配器和待安装路径：

```bash
/usr/bin/python3 -I /home/yezhengran/My_projects/ApexNav/real_world_test_example/can0_autosetup.py
```

在**本机终端**运行一次，并在终端输入 sudo 密码：

```bash
sudo /usr/bin/python3 -I /home/yezhengran/My_projects/ApexNav/real_world_test_example/can0_autosetup.py --install
```

安装器从实际 USB 设备读取序列号，安装 root 所有、普通用户不可写的三个文件：

- `/usr/local/libexec/apexnav-can0-setup.py`：核对 USB 型号、驱动、序列号，只配置固定接口。
- `/etc/systemd/system/apexnav-can0.service`：一次性执行配置，权限限制为 `CAP_NET_ADMIN`，不启动运动程序。
- `/etc/udev/rules.d/80-apexnav-can0.rules`：匹配 `can0`、USB 型号和序列号，设备插入时请求上述服务。

已有同名且内容不同的配置不会被覆盖。已经正确 UP 的接口不重置；UP 但参数不符或故障的接口会拒绝修改，以免中断运行中的控制器。服务不会创建 CAN 数据 socket、发送运动帧或自动运行测试；普通 CAN 模式会参与总线 ACK。

安装后检查（不需要 sudo）：

```bash
systemctl status apexnav-can0.service --no-pager
ip -details link show can0
journalctl -u apexnav-can0.service -n 30 --no-pager
```

预期服务 `active (exited)`、接口 `UP / ERROR-ACTIVE`、500000 bit/s、没有 `LISTEN-ONLY`。重插和重启需要实际验收，不能仅根据安装成功宣称验证过。若手动关闭接口、发生 bus-off、改变接口名或更换适配器，应先诊断；服务不自动反复复位接口。修改系统配置、更新/卸载服务仍可能需要 sudo，这不是无限期的通用 root 授权。

停止实验并关闭底盘电源后，如需撤销自动配置，在本机执行：

```bash
sudo /bin/sh -c 'systemctl stop apexnav-can0.service && rm /etc/udev/rules.d/80-apexnav-can0.rules /etc/systemd/system/apexnav-can0.service /usr/local/libexec/apexnav-can0-setup.py && udevadm control --reload-rules && systemctl daemon-reload && ip link set can0 down'
```

## 本次 10 cm 验证

用户已授权现场有人看护、可操作主电源的单次 10 cm 前进实验，无专用急停。`AGENTS.md` 已按要求移除“必须先验证专用急停”的条件；保留接口、限速、反馈和停止检查。不能用人手阻挡底盘代替断电。

默认只显示离线计划，不打开 CAN：

```bash
python3 /home/yezhengran/My_projects/ApexNav/real_world_test_example/tracer_move_10cm.py
```

执行入口（每次使用新的本地输出目录）：

```bash
python3 /home/yezhengran/My_projects/ApexNav/real_world_test_example/tracer_move_10cm.py \
  --execute --output /home/yezhengran/My_projects/ApexNav/experiment_notes/tracer-mini-bringup-20261207/move-10cm-01
```

程序先纯接收 3 秒，要求系统状态 `0x211`、速度 `0x221`、轮里程 `0x311` 均正常、新鲜且静止。然后保持零速 1 秒并确认 CAN 控制模式。前进最高 0.03 m/s，70 mm 和 90 mm 后分别降到 0.015、0.008 m/s，以左右轮平均增量达到 100 mm 为目标；运动阶段总时限 8 秒，不自动重试。

缺帧超过 250 ms、异常帧、其他控制发送者、反向、轮间差异、速度异常、里程跳变、无进展、控制循环延迟或取消操作会终止运动。结束时连续发送零速至少 1 秒，最多等待 3 秒，要求至少 0.3 秒静止反馈；静止阈值保持线速度 ±5 mm/s、角速度 ±0.02 rad/s、轮里程漂移不超过 2 mm。成功报告必须包含停止验证；程序被强制杀死、系统失效或线缆断开时软件停车不保证送达，现场可直接关闭主电源。

记录保存脚本 SHA256、初始接口、全部收发帧、轮里程与停车结果。100 mm 是轮里程估计，地面实际距离需要现场尺量；打滑、轮径误差不在软件测试中验证。固件的通信超时停车行为尚未在这台机器上独立验收。测试不使用相机或雷达避障，也不会启动 MPC/ROS 导航。

## 单次小角度转向验证

`tracer_turn_10deg.py` 用于核对尚未独立验收的转向方向、角速度单位和停车。
默认只输出离线计划，不打开 CAN；从项目根目录运行：

```bash
PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 -m real_world_test_example.tracer_turn_10deg
```

每次须提前说明实验并取得现场本次准备确认；执行时另外传 `--execute --output 新目录`。
指令固定为原地正角速度（按手册应向左，从上往下看逆时针），不前进、不自动回转。
最高0.1rad/s（约5.7°/s），7°后降到0.05rad/s；运动阶段最多4s。
先只收CAN3s，再保持零速1s；末尾沿用10cm测试的1–3s零速与静止反馈检查。
整个探测通常8s左右，最慢约11s，另留相机启动及记录时间。

同时计算角速度积分和 `(右轮增量−左轮增量)/269mm` 两种转角估计，任一达到10°即停车。
方向错误、两估计差超过4°、中心平移超过8mm、单轮净行程超过35mm、累计行程超过40mm、
转角超过13°、命令角度积分达到12°、1s无进展、反馈失联或循环卡顿均终止，不重试。
报告成功还要求最终两个估计均在7–13°、相互一致且停稳；这是接口容差，不是精准10°标定。
轮里程和角速度反馈可能有共同误差，实际方向仍须现场观察，角度可另用本机RGB-D离线估计。

前进与转向共用内核接收时间戳、CAN错误检测、控制进程互斥和停车逻辑，分别限制允许的发送帧。
旧前进入口仍禁止角速度；新转向入口仍禁止任何线速度。原始收发记录与源码哈希写入新输出目录。
这些是有人看护的固定动作探测，不订阅ROS速度、不做相机避障，也尚未接通规划器到CAN的控制链。

首次实测正角速度实际向左（现场确认），0x311两个原始通道增量为
`+4/-3mm`，按手册默认“左、右”解释时为负转角，因此保护提前停车。
本机后续转向探测应显式传 `--wheel-order right-left`；该选项只解释反馈字段，
不翻转发送的角速度、不自动猜测顺序，也不放宽保护。默认仍为手册顺序 `left-right`。
两种原始通道、解释后的左右轮及所选顺序均写入报告，终止后也保留最终测量值。
第二次现场确认向左约10°并停稳，CAN两种估计为9.61°/8.95°；程序因命令积分预算保护退出，
仍保留`completed=false`。期间用户手动晃动相机，原1.89°视觉底盘转角解释撤回。
这些是当前设备的观测结论，不代表连续自主导航已验收，详见
[转向记录](../docs/experiments/2026-12-07-tracer-turn-guard.zh-CN.md)。

## 协议依据

- [AgileX 官方协议定义](https://github.com/agilexrobotics/ugv_sdk/blob/main/src/protocol_v2/agilex_protocol_v2.h)：CAN ID、字段和字节序。
- [官方协议编解码](https://github.com/agilexrobotics/ugv_sdk/blob/main/src/protocol_v2/agilex_msg_parser_v2.c)：运动速度 m/s × 1000，有符号 16 位、大端序；30 mm/s 对应 `0x111 / 001e000000000000`。
- [Tracer Mini 手册镜像](https://manuals.plus/m/d74df123e186381a163d5886bdc074659c4b6b281f1ee1203f623ff03fc12a49)：表 3.1、3.4、3.9 的状态、控制与轮里程定义。
- [Linux SocketCAN](https://www.kernel.org/doc/html/latest/networking/can.html) 与 [systemd 设备事件](https://www.freedesktop.org/software/systemd/man/latest/systemd.device.html)：接口配置、设备上线时启动固定服务。
