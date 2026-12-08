# Tracer Mini：基于相机与雷达的定位准备

用户在扫描003后确认：底盘积分一圈时实际超过一圈，转向还有真实平移，要求改为
RGB-D与激光雷达主导环境定位，并在运动中纠正位置和朝向。历史平均轮位移为0不等于
车身位置固定。旧CAN积分只保留作预测/诊断，不能据此宣布转角或导航完成。

## 已确认接口与访问限制

- USB枚举`15d1:0000`，产品字符串为Hokuyo URG-Series，Linux设备`/dev/ttyACM0`，
  固定链接`/dev/serial/by-id/usb-Hokuyo_Data_Flex_for_USB_URG-Series_USB_Driver-if00`。
  具体型号尚未读取，不能只凭通用USB标识认定为URG-04LX。
- 串口为`root:dialout 0660`，当前用户不在dialout组、无读写权限，`sudo -n true`提示需要密码。
  不改变系统权限或Docker设备授权，不把CAN的既有自动配置当成新串口授权。
- Jazzy容器已有Open3D 0.19.0、SciPy、NumPy；未找到urg_node、slam_toolbox、rtabmap或
  robot_localization。宿主Humble有slam_toolbox，但没有urg_node；尚未安装或启用任何新驱动。

## 可审阅的型号查询

`real_world_test_example/urg_identify.py`默认只打印计划，`--identify`才打开经sysfs核对的
Hokuyo设备。只允许临时SCIP2.0协议选择与VV/PP/II信息命令；不启用激光、不采集量测、
不修改转速/持久配置、不打开CAN或网络。每条回复校验echo、状态、校验和与长度，
总查询预算6秒，关闭时恢复串口设置；输出省略设备序列号。

协议依据：[Hokuyo SCIP2.0官方规范](https://www.hokuyo-aut.jp/dl/URG_SCIP20_1491897295.pdf)。
用户已用源码`5f98d5f`执行001查询，设备对`SCIP2.0`返回有校验的`0E`，
原程序因此提前退出，尚未读到型号。官方规范说明：默认SCIP2.0设备不需要切换，
`0E`为未定义命令；不能把该回复直接当成设备故障或型号识别成功。
现仅允许切换命令在echo、校验和、回复形状都正确时接受`0E`并继续VV/PP/II；
这三个信息查询仍必须成功，其他错误照常拒绝，输出保留切换状态。
修复提交`40592a6`当时通过6项离线测试，但测试自行生成了校验码，未覆盖真实协议的
信息行分隔符规则；不能把当时的测试结果视为实机协议已通过。

002操作因两条命令被粘为一条而由systemctl拒绝，输出文件为空。用户改用`&&`后
执行003，CAN服务启动成功，但信息查询报告checksum mismatch。复核厂商VV/PP/II
样例（如`PROT:SCIP 2.0;N`、`DMIN:20;4`、`LASR:OFF;7`）定位到脚本错误：
信息行末尾`;`是分隔符，不参与校验；状态行仍按通常规则校验。
现改为明确区分状态与信息行，错误包含命令及信息行序号，不输出可能含序列号的原文。
没有跳过校验或接受多种校验算法。新增厂商固定报文、错误分隔符/校验码、错误脱敏和
分段接收回归；10项离线测试通过，默认CLI只输出计划、不打开设备。

厂商参考：上面的[SCIP2.0规范](https://www.hokuyo-aut.jp/dl/URG_SCIP20_1491897295.pdf)
第20–22页及[URG Network信息报文示例](https://sourceforge.net/p/urgnetwork/wiki/scip_status_en/)。
用户已执行修正版004查询（脚本对应提交`fd16339`），保存到
`experiment_notes/tracer-mini-bringup-20261207/urg-identify-004.json`，未覆盖旧结果。
确认型号URG-04LX-UG01(Simple-URG)，固件3.4.03(17/Dec./2012)、SCIP2.0；
DMIN/DMAX=20/5600mm，ARES=1024、AMIN/AMAX=44/725、AFRT=384、SCAN=600rpm。
设备状态Sensor works well、LASR OFF、MESM IDLE。查询通过，不等于测距或定位已通过。
密码不进入聊天或代码。

## USB换口复查

2026-12-08用户交换相机与USB-CAN的电脑接口。只读枚举确认：D435i在`4-2.3`，
仍为5000 Mbps；同一gs_usb适配器在`3-2.2`，仍叫`can0`；Hokuyo在`3-2.1`，
固定by-id链接有效。CAN现为DOWN/STOPPED且无bitrate，不能据此认为已经可用。
udev的设备序列号匹配与`SYSTEMD_WANTS=apexnav-can0.service`均存在，但服务为inactive，
最后于14:06:18停止，未见这次重新枚举后的启动记录；原因尚未完全确定。
用户执行`sudo systemctl start apexnav-can0.service`后，只读复查服务active/exited，
接口UP、ERROR-ACTIVE、500000 bit/s，无bus error；检查时RX/TX均为0，
本次只证明接口配置恢复，尚未验证新的底盘反馈。不改系统权限或服务文件、不发送运动指令。

用户确认雷达已固定、扫描面水平，但朝向未知。外壳前后边距底盘前缘约3–8cm，
左右边位于中轴线左侧约1–6cm；按外壳几何中心暂估base平面位置为
x=0.15875m、y=0.035m（底盘长0.4275m）。这是待核对的外壳位置，不等于已标定光学中心。
高度只知安装在底盘上，尚未确认扫描面离地高度；用户进一步确认USB接头朝机器人右侧。
yaw仍待结合实测核验，不擅自写成0。

## 首次静止扫描准备

`urg_capture.c`封装官方urg_c库，默认离线，显式采集才核对固定USB设备并获取50帧
（约5秒），不包含CAN或底盘控制。结束校验QT回复及II的LASR OFF/MESM IDLE；
12秒流程检查、15秒软超时，实际调用另加15秒timeout与2秒强制退出界限。
详情、软件包版本和重建命令见[雷达接入说明](../../real_world_test_example/URG.zh-CN.md)。
7项真实SDK+PTY模拟器集成测试通过；正式程序已用`-Wall -Wextra -Werror`构建，
默认入口确认不访问设备。尚未运行真实测距，下一次须单独等待操作者放稳设备。

## 定位验证边界

扫描003（实际运行源码`f25383f`）共212组深度已完成两种离线配准，均只用CAN作初值。
全SE(3)估计约430.237°，但累积高度漂移−0.224m，不可直接作为可靠定位输出。
约束平面但同时估计x/y/yaw时得到432.925°、末尾xy约[−0.199,−0.391]m；
与现场过转及平移观察方向一致，但仍可能含累计漂移，不能把0.44m当成实测位移。
平面配准最低fitness 0.785，最大逐帧平面残差中位数0.01574m；双向闭合差最大
0.01487m/0.6734°。配准耗时中位数0.0671s、最大0.4971s，后者超过现有0.25s位姿
新鲜度要求，尚未接入实时运动控制。这些质量指标也不等于绝对定位精度。
本地报告和脚本位于`experiment_notes/tracer-mini-bringup-20261207/scan-run-003/`，
包括`depth-se3-replay.json`、`depth-planar-replay.json`及各自的回放脚本；原始深度在
`outputs/real_world/scan-map-20261207-003/observations.npz`。没有重启真实设备。

采用环境观测定位后仍需验证跟踪质量和失联停车；不能在视觉/雷达失效时静默回退为
未经校正的CAN朝向继续行驶。雷达安装位置、朝向、时间同步和测距尚未核验，
传感器融合与ROS→CAN路径跟踪尚未完成实机验收。
