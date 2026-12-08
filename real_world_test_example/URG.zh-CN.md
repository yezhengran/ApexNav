# URG-04LX-UG01 接入

2026-12-08元信息查询004确认Hokuyo URG-04LX-UG01（Simple-URG），SCIP2.0，
固件3.4.03；状态为Sensor works well、LASR OFF、MESM IDLE。
首次静止测距001已完成50帧，QT及LASR OFF/MESM IDLE均确认。
安装朝向、时间同步与运动定位尚待验证。

`urg_identify.py`只查询元信息；`urg_capture.c`使用官方`urg_c`库进行单次静止采集。
均默认离线，不启动底盘。每次真实采集先通知操作者并等待设备放稳。

## 用户授权的串口访问配置

用户2026-12-08要求不再为每次雷达采集输入sudo密码，明确授权此次定向权限配置。
`urg_access_setup.py`默认只读预览；操作者一次执行以下安装命令：

```bash
sudo /usr/bin/python3 -I /home/yezhengran/My_projects/ApexNav/real_world_test_example/urg_access_setup.py --install
```

只创建root所有、0644的`/etc/udev/rules.d/99-apexnav-urg-access.rules`：匹配
ttyACM、Hokuyo的15d1:0000及厂商/产品字符串、当前USB `ID_PATH`，将匹配串口设为
原sudo调用者UID所有、0600。无设备USB序列号，因此以当前物理USB接口限定，
同接口重插仍适用；改插其他接口不会自动放开权限。规则无RUN/PROGRAM命令，
安装器仅重载规则、触发该tty的change事件并检查结果，不打开串口或启动采集。
已有不同内容、符号链接或保护权限不合格的同名文件均拒绝覆盖。
不修改组成员、sudoers、系统服务或Docker；不保存密码，无后台特权程序。

依据[systemd udev手册](https://www.freedesktop.org/software/systemd/man/latest/udev.html)：
OWNER/MODE设置设备节点权限，`:=`阻止后续规则改写；本机udev249支持该操作符。
首次安装仍需操作者终端sudo，成功后普通账号可直接运行相同有限采集工具；
无需退出登录，代理仍按每次实测准备确认启动，免sudo不等于持续运动授权。

2026-12-08操作者已安装成功，代理以普通UID1000复查：`/dev/ttyACM0`所有者1000、
权限0600、`os.access(R_OK|W_OK)=true`；规则root所有、0644且内容与预期完全一致。
本次只核验权限元信息，未打开串口；免sudo实际采集和重插恢复尚待下一次有准备确认的实验。

撤销方法：操作者删除上述唯一规则并执行`sudo udevadm control --reload-rules`，
停止采集后重插雷达，使新设备节点恢复发行版默认权限。若要换USB接口，先撤销旧规则、
再在新接口重跑只读预览和安装；不要把匹配扩大到所有串口。

## 驱动与本地构建

宿主使用Ubuntu22.04，因此只将对应发行版的C库解包在项目忽略目录。
此库只依赖libc，不运行Humble ROS节点；现有Jazzy容器与ROS运行环境保持不变。
SDK解包阶段未安装系统软件或修改权限；随后按上面的用户授权另行配置了专用udev规则。
未修改dialout组、sudoers或Docker设备权限。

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
不包含CAN、相机、ROS、网络监听器或底盘速度控制；专用udev规则安装后可由普通账号读取串口。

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

## 静止联合记录

`record_static_sensors.py`默认只打印离线计划，`--record`以普通账号启动本机相机
与只读CAN，并接收另一个有限URG进程的JSONL管道；拒绝root运行、普通文件输入和
复用已有输出目录。串口权限配置前仅URG采集使用sudo；配置成功后管道两侧均为普通账号。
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
set -o pipefail
/usr/bin/timeout --signal=INT --kill-after=2s 15s experiment_notes/tracer-mini-bringup-20261207/urg-sdk/urg_capture --capture | /usr/bin/python3 -m real_world_test_example.record_static_sensors --record --output OUTPUT
```

上面为权限配置后的普通账号命令，两个进程均不使用sudo。
原始雷达、RGB-D和CAN只留本地，summary明确记录
`time_is_synchronized=false`、`navigation_ready=false`。

首次联合记录001已在源码`9646697`完成：50帧雷达、28帧RGB-D、282条CAN，
23张图像与雷达接收区间重叠，耗时7.58秒、零反馈运动、关闭验证通过。
棋盘格板靠椅子，用户说明不完全竖直、下沿接地；只能作方向诊断，外参和时钟未完成标定。

第二次联合记录002由代理在用户准备确认后以普通账号完成，实际采集源码`94be87e`：
50帧雷达、28帧RGB-D、284条CAN，22帧曝光与雷达接收区间重叠；7.10秒完成，
全程零反馈运动，QT及空闲确认通过。首次免sudo真实联合采集已验证；重插恢复仍未实测。
本地记录为`experiment_notes/tracer-mini-bringup-20261207/urg-rgbd-static-002/`。

## 雷达定位模块（受限转向验证中）

`laser_registration.py`用相邻扫描的局部直线同时估计x/y/yaw，不假设车身绕固定点转动。
采用稳健点到线配准，检查重叠、几何可观测性、残差、双向闭合与单次增量。
只在雷达坐标输出；雷达偏离底盘中心造成的转动杠杆位移需通过外参转换，不能直接
把雷达平移当成底盘中心平移。未完成全局重定位、闭环或运动去畸变。
定位样本取0.30–4.095m，不把其他射线当作自由空间；原始近回波必须保留给避障模块。

`laser_tracking.py`另校验逐帧序号、设备tick回绕、主机接收间隔和200ms接收新鲜度；
任一次配准/时间失败都会锁定无效，后续样本不自动恢复，不以CAN或零位姿冒充定位成功。
消费者仍须在使用时调用`sample(当前单调时间)`，不能把配准开始前的时间当成结束时间。
接收新鲜度不等于时钟同步，当前模块没有串口、CAN发送、ROS或硬件执行入口。

离线复算已保存的有限50帧记录（报告必须为新文件，不会打开设备）：

```bash
OPENBLAS_NUM_THREADS=1 /usr/bin/python3 -m real_world_test_example.replay_laser_pose \
  --laser-jsonl experiment_notes/tracer-mini-bringup-20261207/urg-rgbd-static-002/laser.jsonl \
  --output /tmp/apexnav-laser-replay-new.json
```

002的49对扫描全部通过，静止累计最大位移约1.40cm、最大角度约0.186°；
这是短时静止漂移，不是绝对定位精度或运动验收。18项离线测试覆盖几何和时间失效边界。

`record_static_sensors.py --record --track-laser --output OUTPUT`在同一次有限静止采集
中逐帧配准，保存`live-laser-poses.json`和处理/接收到结果的实际延迟；仍无CAN发送接口。
处理结束时再次检查新鲜度，等待下一帧期间也检查超时；失败锁定无效并结束本次记录。
全50帧和停止确认齐全才通过。用户准备确认后的003实时静止检查已在源码`b4a4541`
通过：50帧实时定位、28帧RGB-D、267条CAN，22帧图像区间重叠，7.619秒完成。
接收到结果的延迟中位数21.33ms、最大40.66ms；配准处理最大15.29ms。
最大静止位移6.74mm、角度0.262°，不解释为绝对精度。QT/空闲确认通过，CAN TX仍为0。

## 观测闭环小角度测试

`tracer_laser_turn.py`默认只打印计划，明确`--execute`才进行单次左转。
`--target-deg`仅允许5或10，默认10°。
最高0.1rad/s，末段0.05rad/s，运动最多3秒，另有12°指令积分与轮行程限制。
雷达相对角达到目标减0.5°即进入停车；CAN角度/轮行程只作故障检查，不替代雷达完成条件。
同时估计雷达平移并限幅8cm（包含偏置安装的杠杆位移），不假设转向固定在原地。
不前进、不回转、不自动重试，不连接导航规划器或启用障碍绕行。

`probe_sensors.py`持有本次启动的相机和固定50帧雷达进程；数据保存在本地。
先检查静止CAN/相机、发送零速并确认模式，再取得至少6帧稳定雷达位姿后才允许非零指令。
相机失联/过期、雷达配准失败或超过200ms、CAN故障、取消及超时均进入零速停车验证。
传感器线程不在读设备或配准时持有控制侧锁，控制线程可独立判断过期。
若配准失败，继续排空同一次有限雷达采集以获得QT/II结果，位姿不自动恢复；
无完整关闭确认不得报告实验成功。

启动前仍需操作者放稳设备并确认整机四周至少30cm空隙；这次短转依赖现场清空范围，
不是已经完成自主避障的导航。运行时使用单线程NumPy，并给整个入口加外部时限：

```bash
# 仅在本次运动准备确认后运行，OUTPUT必须是新目录。
OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 /usr/bin/timeout --signal=INT --kill-after=3s 40s \
  /usr/bin/python3 -m real_world_test_example.tracer_laser_turn --execute --output OUTPUT
```

100项相关单元测试通过；2项新增真实urg_c+伪串口+实时线程集成及7项原驱动集成通过。
新增集成首次正常场景曾触发新鲜度拒绝，具体调度原因未定位；诊断运行及随后复测通过，
200ms限制未放宽，错误现在包含帧号/接收年龄。实机遇到同类延迟会停查，不自动重试。
001在源码`64f6532`实际执行一次：约2.23秒后雷达第27帧未收敛，程序停车、静止反馈通过，
操作者确认停稳；目标10°未完成，没有重试。相机独立离线估计最终8.39–8.48°，
CAN累计9.18°；完整50帧雷达和38帧RGB-D保留，激光关闭已验证。

后续诊断确认小幅重复数值循环，增加显式`--resolve-small-cycles`（默认关闭）：
连续A/B/A/B重复误差≤1e-7m/1e-7rad、跨度≤0.5mm/0.0002rad时，选低稳健代价端点并
重新检查全部几何质量，其他非收敛仍拒绝。回放程序也支持此选项；200ms新鲜度、
失效锁定与运动限幅保持。001重算全部49对通过、末尾7.99°；这是离线结果，
不能覆盖或改写001在线失败记录。105项相关单元与2项管道集成验证通过。

002已在源码`f6d9f77`按原有运动预算完成5°验证，使用上述命令并追加
`--target-deg 5 --resolve-small-cycles`：运动1.887秒、雷达停车核验角4.782°，
50帧在线跟踪全部通过，激光关闭/静止反馈/现场停稳均确认。独立RGB-D端点估计
4.685–4.886°；仍是雷达实时控制、RGB-D保存后独立比较，尚未接入ROS环境位姿建图、
实时融合与完整导航。详见
[观测定位实验记录](../docs/experiments/2026-12-08-tracer-observation-localization.zh-CN.md)。
