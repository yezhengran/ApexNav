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
6项离线测试通过，包括两个新增兼容/拒绝回归；不打开真实设备。

已请用户再次执行修正版型号查询，保存为
`experiment_notes/tracer-mini-bringup-20261207/urg-identify-002.json`，不覆盖001。
密码不进入聊天或代码；实际型号仍待本次查询，不能报告雷达测距已通过。

## USB换口复查

2026-12-08用户交换相机与USB-CAN的电脑接口。只读枚举确认：D435i在`4-2.3`，
仍为5000 Mbps；同一gs_usb适配器在`3-2.2`，仍叫`can0`；Hokuyo在`3-2.1`，
固定by-id链接有效。CAN现为DOWN/STOPPED且无bitrate，不能据此认为已经可用。
udev的设备序列号匹配与`SYSTEMD_WANTS=apexnav-can0.service`均存在，但服务为inactive，
最后于14:06:18停止，未见这次重新枚举后的启动记录；原因尚未完全确定。
请用户执行`sudo systemctl start apexnav-can0.service`恢复已安装配置，
不改系统权限或服务文件、不发送运动指令；恢复结果待复查。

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
