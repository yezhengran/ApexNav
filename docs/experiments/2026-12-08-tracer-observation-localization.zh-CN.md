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
4项离线测试通过：校验/序号脱敏、错误回复拒绝、命令白名单、默认离线与权限错误报告。
已请用户在自己的终端通过`sudo /usr/bin/python3 -I .../urg_identify.py --identify`执行一次，
输出保存在本地`experiment_notes/tracer-mini-bringup-20261207/urg-identify-001.json`。
密码不进入聊天或代码；目前实际型号查询仍待执行，不能报告雷达测距已通过。

## 定位验证边界

扫描003共212组深度正在进行离线配准。全SE(3)估计约430.237°，与现场过转一致，
但累积高度漂移表明不可直接作为可靠定位输出。继续检查平面约束下的x/y/yaw联合估计、
双向配准一致性与耗时；这是处理已保存数据，不重新启动设备。

采用环境观测定位后仍需验证跟踪质量和失联停车；不能在视觉/雷达失效时静默回退为
未经校正的CAN朝向继续行驶。雷达安装位置、朝向、时间同步和测距尚未核验，
传感器融合与ROS→CAN路径跟踪尚未完成实机验收。
