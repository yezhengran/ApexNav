# URG-04LX-UG01 接入

2026-12-08元信息查询004确认Hokuyo URG-04LX-UG01（Simple-URG），SCIP2.0，
固件3.4.03；状态为Sensor works well、LASR OFF、MESM IDLE。
首次静止测距001已完成50帧，QT及LASR OFF/MESM IDLE均确认。
安装朝向、时间同步与运动定位尚待验证。

`urg_identify.py`只查询元信息；`urg_capture.c`使用官方`urg_c`库进行单次静止采集。
均默认离线，不启动底盘。每次真实采集先通知操作者并等待设备放稳。

## 驱动与本地构建

宿主使用Ubuntu22.04，因此只将对应发行版的C库解包在项目忽略目录。
此库只依赖libc，不运行Humble ROS节点；现有Jazzy容器与ROS运行环境保持不变。
未安装系统软件、修改dialout/udev/sudoers或Docker设备权限。

本次包：`ros-humble-urg-c=1.0.4001-4jammy.20261031.125207`，来自ROS软件源；
deb SHA256：`8c20a57a108c552f2ca309d7070133cfd4c58073e1b7f2ef66a39dd598c0217b`。
本地解包前缀为`experiment_notes/tracer-mini-bringup-20261207/urg-sdk/root/opt/ros/humble`。
上游源：[ros-drivers/urg_c](https://github.com/ros-drivers/urg_c)。不提交二进制或SDK副本。

在项目根目录构建（只编译，不访问设备）：

```bash
URG_SDK_PREFIX="$PWD/experiment_notes/tracer-mini-bringup-20261207/urg-sdk/root/opt/ros/humble"
gcc -std=c11 -O2 -Wall -Wextra -Werror \
  -I "$URG_SDK_PREFIX/include" real_world_test_example/urg_capture.c \
  -L "$URG_SDK_PREFIX/lib" -Wl,-rpath,"$URG_SDK_PREFIX/lib" -lurg_c -lm \
  -o experiment_notes/tracer-mini-bringup-20261207/urg-sdk/urg_capture
```

不要对真实程序定义`URG_CAPTURE_TEST`；该宏仅供测试二进制连接伪终端，
正式构建固定by-id并验证sysfs的Hokuyo USB标识。

## 单次静止采集的边界

显式`--capture`才访问雷达：锁定设备、核对型号/几何参数，固定50帧、全范围682束、
10Hz，不自动重试扫描。不能更改设备路径、帧数、转速或命令类型。保存原始毫米值与
设备毫秒tick、主机接收时间；小于20的值可能为错误码，等于最大量程也不能当成有效障碍点。
首次数据标为`laser_unaligned`，不发布base_link TF，不据此启动导航。

驱动初始化含协议连接/停止及参数查询；采集启动激光，退出发送QT并单独校验II回复的
LASR OFF与MESM IDLE。收满帧数、QT成功及空闲状态验证全部通过才报告completed。
坏帧、失联、重复/跳变时间或取消均结束采集。设备tick可回绕，尚未与相机时钟标定，
输出明确标注`time_is_synchronized=false`；主机接收时间不是已校准的采样时间。

程序有12秒采集流程检查及15秒软超时；调用时必须外加
`/usr/bin/timeout --signal=INT --kill-after=2s 15s`，避免第三方驱动异常阻塞。
强制终止或串口断连时不能保证收到关闭激光确认，需检查输出summary，不能自动宣布通过。
不包含CAN、相机、ROS、网络监听器或底盘速度控制；读取串口需操作者在自己的终端使用sudo。

## 离线验证

10项信息协议单元测试采用厂商固定报文校验分号规则。
7项采集集成测试把真实`urg_c`库连到PTY模拟器，覆盖有限扫描及tick回绕、坏校验、
超时、重复tick、关闭验证失败、参数变化不启动扫描、SIGINT退出与默认离线。
测试不连接真实相机、雷达或CAN。

```bash
PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 -m unittest tests.unit.test_urg_identify -v
URG_SDK_PREFIX="$PWD/experiment_notes/tracer-mini-bringup-20261207/urg-sdk/root/opt/ros/humble" \
  PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 -m unittest tests.integration.test_urg_capture -v
```

安装记录：用户确认雷达固定、水平、USB接头朝机器人右侧；外壳中心粗估
相对底盘几何中心前0.159m、左0.035m。光学中心高度及yaw仍需核验。
厂商[尺寸图](https://www.hokuyo-aut.jp/p/plan/urg_04lx_ug01_ed.png)与
[产品规格](https://www.hokuyo-aut.jp/search/single.php?serial=166)供安装核对。

## 静止联合记录（待实测）

`record_static_sensors.py`默认只打印离线计划，`--record`以普通账号启动本机相机
与只读CAN，并接收另一个有限URG进程的JSONL管道；拒绝root运行、普通文件输入和
复用已有输出目录。仅URG串口采集使用sudo，不修改设备权限或持久授权。
整体采集预算20秒，另预留最多8秒清理；相机仅绑定127.0.0.1，关闭本次启动的相机进程。
上游雷达仍固定50帧，并使用15秒timeout/2秒强制退出界限，不自动重试。

完整校验元信息、全部扫描、设备tick/主机时间连续性及关闭确认；至少需要5张RGB-D
曝光时间位于雷达接收时间区间内，并记录有效CAN反馈。管道阻塞、相机退出、反馈失联、
收到运动反馈或重叠不足均失败。收到运动反馈只能终止记录，此工具没有底盘停车发送功能。
它不运行ROS、规划、目标识别或云端调用，也不发布位姿或TF；CAN积分只作诊断。
时间区间重叠**不等于时钟已同步**，更不能直接拿来验证运动中的定位精度。

首次联合记录拟让操作者在底盘正前方约0.8–1m、对齐中轴线放置不透明纸箱
（高至少40cm、宽至少25cm），保持设备和纸箱静止，用已知前方物体核对雷达yaw，
并结合RGB-D检查7–22cm近回波是否来自机身/支架；不预设USB面与零度射线关系。
近回波尚未分类，不建立自动自体过滤，未命中/无效射线仍为未知。

每次执行前另行通知并等待现场准备。命令模式如下（OUTPUT必须为新的本地目录）：

```bash
cd /home/yezhengran/My_projects/ApexNav
sudo -v && sudo -n /usr/bin/timeout --signal=INT --kill-after=2s 15s experiment_notes/tracer-mini-bringup-20261207/urg-sdk/urg_capture --capture | /usr/bin/python3 -m real_world_test_example.record_static_sensors --record --output OUTPUT
```

`sudo -v`在管道启动前完成用户终端密码输入，避免输密码时间耗尽记录预算；
这不是永久sudo授权。原始雷达、RGB-D和CAN只留本地，summary明确记录
`time_is_synchronized=false`、`navigation_ready=false`。
