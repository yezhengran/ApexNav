# 实机环境位姿与有界动作

2026-12-08起，实机传感器节点默认使用雷达环境位姿，不再默认用CAN积分。
新动作入口是 `python -m real_world_test_example.tracer_environment_scan`：默认只打印计划，
`--action left360`（默认）和 `--action forward10` 分别为单次左转一圈、前进10cm。
执行需要 `--execute --output <新的本地目录>`，每次均须先通知并等待操作者放稳设备。
新前进路径已通过离线检查，本次现场授权/实验只覆盖转圈；不因新增选项自动执行前进。
旧 `tracer_move_10cm.py`、`tracer_scan.py` 保留历史CAN诊断复现，不作为新导航执行入口。

## 统一的参考值

- 雷达10Hz相对固定关键帧估计平移及旋转；超过5°或4cm才更换关键帧，静止时不累计逐帧偏差。
  禁止CAN初值、失联时CAN替代或把平移强制置零。历史50帧诊断仍保留旧相邻帧算法。
- 显式小循环处理允许2–4个数值解严格重复两周期，任意两解跨度仍不超过0.5mm/
  0.0002rad；选实际残差最低者后仍检查原几何质量及双向闭合。不接受普通不收敛，
  不放宽15mm/0.5°双向一致性门槛，也不在定位失效后恢复运行。
- 通过 `T_B0_B = T_B_L * T_L0_L * inverse(T_B_L)` 将雷达位置换算到底盘中心。
  转动时传感器绕圈不等于底盘平移；真实滑动仍保留。正前方为起始底盘X，左侧为Y。
- base_link仍取车身外形几何中心，不更改地图/碰撞坐标。手册尺寸图比例估计驱动轮轴
  比该中心靠前约13cm（估计误差约2.5cm）；原地差速转向绕轮轴，车身中心本来会走圆弧。
  指标同时报告车身中心位移和 `drive_axle_displacement_m`，不能把正常圆弧当成全部滑移，
  也不将测量平移清零。转向偏移保护改查轮轴中点；车身整体另受40cm位移上限约束。
- yaw连续累计，不在±180°折返。转圈末段355°–365°与起始扫描配准：角度修正超过5°、
  位置修正超过6cm或原配准质量不合格即停止，不能无条件把结果设为360°。
- 控制器、`environment-pose.json`、`base-poses.json`及 `summary.json` 的主要距离/角度
  使用同一份环境位姿。CAN角度另名为 `can_diagnostic_angle_deg`，只用于对照和故障检查。
- RGB-D记录后由 `verify_environment_recording.py` 独立进行深度SE(3)配准、连续角度累计
  和首尾核对，不使用CAN/雷达初值。不声称已完成在线RGB-D/雷达融合。

安装暂用 `config/tracer_mini_laser_estimated.json`：雷达在底盘中心前15.875cm、左3.5cm、
高25cm，yaw约−1.36°；来自用户安装范围、手册和棋盘格方位，非精密外参标定。
保留约4cm位置、3°朝向的估计不确定性。相机与雷达15cm间隔的估计和旧相机后偏15cm
相矛盾，故RGB-D平移不强行融合；本次用其角度独立核对。
雷达使用主机接收时刻，扫描时间不确定性按100ms显式标记；没有宣称硬件同步。
相机曝光时刻只能在两个真实雷达位姿之间插值，不用CAN补时间、不外推。
若最新图像领先于最新雷达位姿，ROS保留这一对RGB-D等待后续位姿，不在等待期间
反复换成更新图像；待处理曝光超过0.5秒仍停止，期间持续检查相机会话和新鲜度。

## ROS发布

`sensor_node.py --run --environment-pose <实验目录>/environment-pose.json` 另需原有
`--calibration`、`--output`；估计外参仍须显式 `--allow-diagnostic-calibration`。
发布 `/localization/odom`、world→base_link TF和 `/real_world/localization_status`，
source=`lidar`，角速度与线速度也由环境位姿差分得到。
RGB-D映射使用曝光时刻的插值位姿，失联/更换原点/帧停滞则停止发布并报错。
显式 `--odometry-source can-diagnostic` 仅发布 `/diagnostics/chassis/odom`，
不发布世界TF或地图深度/位姿，不能冒充主要定位来源。

此有限转圈程序不接 `objectnav/action_request`；该接口的新实现见
[有界动作执行器](ACTION_EXECUTION.zh-CN.md)，目前仅完成合成控制/碰撞/回执验证。
真实行走、地图与停止距离尚待联合验收，不能把一次转圈验收写成完整自主找物成功。
第三次实测独立首尾核验为RGB-D 359.44°、近同时刻雷达359.54°，实际约一圈；
在线累计位姿在闭合前保护退出，约3.94°/8.4cm累计差尚需处理。详见
[独立实验记录](../docs/experiments/2026-12-08-tracer-environment-motion.zh-CN.md)，不将停车后核验冒充在线正常完成。

## 有界运行和复现

左转最高0.2rad/s，最后10°降至0.05rad/s，45秒运动上限，约359.5°发停车指令；
停止后检查357°–363°、起始扫描闭合和环境位姿静止。轮轴中点偏移超过12cm或车身中心超过40cm、
雷达位姿超过200ms、相机超过500ms、CAN异常或循环延迟超过100ms均停止，不自动重试。
前进只允许0–0.03m/s、最长8秒，环境前移到9.8cm发停车；侧移/朝向偏差超限停止。
轮行程与指令积分另有绝对故障预算，不用它们决定目标完成。

`urg_capture.c --capture-revolution` 使用官方驱动连续模式，但包装器固定600帧、
67秒流程限制、70秒alarm及外部70秒timeout，结束验证QT/激光OFF/IDLE。
保持旧 `--capture` 50帧行为。新二进制独立构建为忽略目录下 `urg_capture_revolution`，
相邻JSON记录源码与二进制SHA256；不覆盖旧已验证二进制。
总控制进程外加85秒timeout，失败后不自动重启。

相机venv从易丢失的 `/tmp` 移到忽略目录
`experiment_notes/tracer-mini-bringup-20261207/camera-venv`，pyrealsense2固定2.56.5.9235。
没有修改系统权限、Docker配置或启动云模型请求。
