# 一次完整实机目标导航

`navigation_session`直接运行已有`objectnav_node --navigate`与共享Q8-C2状态机，
不是静止检查或旧目标坐标的直线靠近。前方150°雷达负责地图/定位/动作完成，
RGB-D用于目标检测、深度与复查。保持原融合、条件Qwen、Top5和主动再观测；
实机无400步后退化规则，失败不自动重启。

2026-12-11按用户要求，整轮入口默认`--tolerance-profile navigation`：
动作完成/纠偏/发布指标使用前方150°雷达，RGB-D只用于找物。
25cm前进的终点允许20–30cm、横向偏差最多8cm、终点朝向偏差最多8°；
18°转向终点允许14–22°、轮轴中点偏移最多12cm。运行中仍瞄准25cm和18°，
实际结果如实写入回执，不把容差范围内的结果改成理想值。
雷达配准采用`front150_navigation`，允许25%重叠、5cm中位残差、10cm的80分位残差、
正反配准差最多4cm/2°；这些是接受界限，不是精度保证。
`--tolerance-profile strict`恢复先前整轮的运动界限和`front150_relaxed`雷达配置。
每轮`source.json`及执行器报告保存实际档位和数值，详见
[宽松档验证记录](../docs/experiments/2026-12-11-tracer-navigation-tolerance.zh-CN.md)。

默认`/usr/bin/python3 -m real_world_test_example.navigation_session`仅输出计划。
实际`--execute`仍须在说明本轮内容、时长、是否运动后，等待操作者本次放稳确认。
`--cloud-review`表示本任务已获图片上传授权，必须指定已有`--budget-ledger`，不能重置费用。

## 固定有限预算

- 任务800秒，动作执行器840秒；雷达最多9000帧（900秒），驱动910秒外层时限。
- 最多64个动作、累计请求前进6米、累计转向720°；不扩大每动作几何/限速：
  前进25cm、转向18°，最高0.03m/s与0.1rad/s，每动作最多15秒。
- 实机固定相机没有俯仰执行器。初始观察改为20个18°左转；仿真的26步含俯仰序列保持。
- 初始周围40cm空地来自本轮现场确认，仅用于启动覆盖；激光障碍优先，不当成实测。
- 每步保持环境定位新鲜度、碰撞、CAN故障、100ms命令看门狗、有限动作和停稳回执。
  旧`action_executor_node`默认仍只允许运行短测预算，长任务需显式`--navigation-session`。

## 本轮依赖与入口

以主机普通账号运行；容器`apexnav-jazzy-egl`使用现有host网络。
`--output`、安装参数、账本、overlay都必须位于同一仓库bind mount，输出目录不能已存在。
预先构建`urg_capture_navigation`及其源码/二进制SHA清单，不在启动时临时改代码。
当前C++独立overlay为`outputs/build/tracer-session-20261211/install/setup.bash`，
继承`tracer-recording-20261211`的真实栅格导出与front150实现。

```bash
/usr/bin/python3 -m real_world_test_example.navigation_session --execute --cloud-review \
  --output <新的任务目录> --calibration <相机外参.json> \
  --laser-self-mask <支架掩膜.json> --budget-ledger <原任务账本.json> \
  --overlay outputs/build/tracer-session-20261211/install/setup.bash \
  --ffmpeg /home/yezhengran/miniconda3/envs/unigoal/bin/ffmpeg
```

任务启动后先启用有限传感器；动作执行器通过静止检查并返回ready，再启动本轮规划器。
同一token贯穿观测、动作请求和回执。子进程失败即停止整轮，不再执行后续动作。
退出先停止目标逻辑和CAN执行器，然后停止地图/相机桥和传感器，保留全部已有记录。

## 查看结果

任务目录包含`source.json`、`session.json`、`objectnav/`决策、`executor/`实际动作和停车回执、
`sensors/frames/*.npz`米制深度、`view/rgbd.mp4`、`maps/occupancy.png`和原始栅格/轨迹。
视频在传感器退出后离线导出，不占用运行中的定位线程。

正常任务通常在9000帧前结束：采集报告标记为未完成固定帧数，已收集前缀完整留存，
独立`laser-stop.json`记录QT与OFF/IDLE证据；不能把中断前缀描述为9000帧完整采集。
地图中断也保存收到的快照。`planner_reported_arrival`只表示原FSM返回REACH_OBJECT，
仍需结合停稳回执、终点观测与现场确认判断是否到达目标；不将程序退出等同成功。

仅作找物的相机出现短暂超时/时效不合格帧时，桥接与长任务记录器最多等待约2秒，
记录`camera-gaps.json`并丢弃这些帧。有效帧仍须年龄≤0.5秒、RGB/深度差≤40ms，
不得用旧图释放下一动作。持续缺帧仍停止；雷达定位/碰撞看门狗和旧RGB-D避障模式不变。

地图桥若读后发生调度延迟、快照超过200ms，会立即重读一次最新快照；两次均需通过
原时效与身份检查，不发布旧帧、不设置额外等待期。重复过期或会话/几何异常仍停止。
桥接总结保存`snapshot_refreshes`，包含帧号和年龄；执行器的时效检查保持。
