# 一次完整实机目标导航

`navigation_session`直接运行已有`objectnav_node --navigate`与共享Q8-C2状态机，
不是静止检查或旧目标坐标的直线靠近。前方150°雷达负责地图/定位/动作完成，
RGB-D用于目标检测、深度与复查。保持原融合、条件Qwen、Top5和主动再观测；
实机无400步后退化规则，失败不自动重启。

2026-12-11按用户要求，整轮入口默认`--tolerance-profile navigation`：
动作完成/纠偏/发布指标使用前方150°雷达，RGB-D只用于找物。
兼容模式`--control-mode discrete`下，25cm前进的终点允许20–30cm、横向偏差最多8cm、终点朝向偏差最多8°；
18°转向终点允许14–22°、轮轴中点偏移最多12cm。运行中仍瞄准25cm和18°，
实际结果如实写入回执，不把容差范围内的结果改成理想值。
雷达配准采用`front150_navigation`，允许25%重叠、5cm中位残差、10cm的80分位残差、
正反配准差最多4cm/2°；这些是接受界限，不是精度保证。
仅导航档在旧关键帧双向一致性失败时，允许同一新鲜扫描改与紧邻上一成功扫描匹配一次；
全部质量门槛保持，成功才更新参考。替代失败仍锁止，不能恢复过期或已失效定位。
每帧保存参考替换证据，首次及退出故障另存`sensors/laser-errors.json`，见
[参考帧修正记录](../docs/experiments/2026-12-17-tracer-laser-reference.zh-CN.md)。
`--tolerance-profile strict`恢复先前整轮的运动界限和`front150_relaxed`雷达配置。
每轮`source.json`及执行器报告保存实际档位和数值，详见
[宽松档验证记录](../docs/experiments/2026-12-11-tracer-navigation-tolerance.zh-CN.md)。

默认`/usr/bin/python3 -m real_world_test_example.navigation_session`仅输出计划。
实际`--execute`仍须在说明本轮内容、时长、是否运动后，等待操作者本次放稳确认。
`--cloud-review`表示本任务已获图片上传授权，必须指定已有`--budget-ledger`，不能重置费用。

## 连续控制（整轮默认）

`--control-mode continuous`启用同一Q8-C2 FSM的连续分支；`discrete`保留原18°/25cm动作。
这不是旧`ExplorationFSM_traj`的简化目标逻辑。雷达约10Hz持续定位/占据建图，
同一前沿/候选/环带规划器每0.5秒重规划，发布10Hz路线心跳；独立CAN执行器50Hz
按当前雷达位姿跟随完整A*折线，0.3m前视、限加速度，路线更新不强制停车。
初始扫描改为按雷达累计角度连续左转一圈，中途语义核验可暂停，随后补齐剩余角度。

DINO/SAM/ITM在单独线程中只处理一张固定曝光图像，不排队积压旧帧；ROS继续处理
心跳与目标事件。世界坐标投影仍使用曝光时的相机/底盘位姿，旧推理结果不覆盖
当前雷达里程。单次本地推理最多30秒，超时停止任务。CPU模型没有因此变快，
只是常规行驶不再等每次识别结束。

Qwen核验、比较、主动观测的指定采样点仍停车；采样点必须取得停稳后的新图，
保持Top5、每对象两次类别核验、候选来源和无400步截止。连续模式的48/24观测预算
以已提交的观测序号计数，不把50Hz控制tick当作仿真动作。按离散动作次数判断
卡住的逻辑仅在连续分支停用，改由3秒无环境运动进展停止，防止低速下误报卡住。

执行器仍是唯一CAN所有者，保存`executor/continuous.jsonl`中的实际位姿、速度和距离。
路线/语义心跳超过750ms，位姿失效、重复控制源或100ms控制循环失联均结束任务。
正常移动仍限制0.03m/s、原地0.1rad/s、边走边转0.06rad/s。

连续模式把车身及已测外伸设备外的8cm余量作为减速区，进入时限制到0.015m/s、
0.05rad/s；4cm余量为停车边界，未知区域仍不能穿过。所有障碍保留，不删除桌腿回波。
触及停车边界先发零速并通知共享规划器重新规划，不立即退出整轮；持续受阻10秒仍
没有可执行运动则结束。全景左转受阻只尝试一次右转；两侧都受阻就用已有部分地图
规划，不把部分扫描标记为完成360°。总转角/时长预算不增加。
规划膨胀半径使用安装掩膜中的最大左右外伸距离加8cm，当前约51.5cm，提前避开
笔记本支架可能扫到的障碍；执行器仍用矩形完整外廓逐条检查，而非以规划成功代替检查。

累计行程/绝对转角仅计实际非零命令期间及停车后0.5秒，排除长时间静止定位抖动；
仍完全来自雷达。`continuous-metrics.json`另存未过滤的原始位姿累计量和命令积分，
便于区分抖动与任务运动，不将这些测量值写成理想值。

## 固定有限预算

- 任务800秒，动作执行器840秒；雷达最多9000帧（900秒），驱动910秒外层时限。
- 连续模式累计雷达轮轴行程最多6米、绝对转角最多720°，同时限制独立命令积分；
  不每25cm/18°停车。离散兼容模式最多64个动作、每动作15秒及原几何保持。
- 实机固定相机没有俯仰执行器；连续模式先连续补图，离散模式保留20个18°左转。
  仿真的26步含俯仰序列保持。
- 初始周围40cm空地来自本轮现场确认，仅用于启动覆盖；激光障碍优先，不当成实测。
- 始终保持环境定位新鲜度、碰撞、CAN故障、100ms命令看门狗、有限动作和停稳回执。
  旧`action_executor_node`默认仍只允许运行短测预算，长任务需显式`--navigation-session`。

## 本轮依赖与入口

以主机普通账号运行；容器`apexnav-jazzy-egl`使用现有host网络。
`--output`、安装参数、账本、overlay都必须位于同一仓库bind mount，输出目录不能已存在。
预先构建`urg_capture_navigation`及其源码/二进制SHA清单，不在启动时临时改代码。
当前C++独立overlay为`outputs/build/tracer-continuous-clearance-20261211/install/setup.bash`，
继承`tracer-continuous-20261211`、`tracer-session-20261211`及`tracer-recording-20261211`。

```bash
/usr/bin/python3 -m real_world_test_example.navigation_session --execute --cloud-review \
  --output <新的任务目录> --calibration <相机外参.json> \
  --laser-self-mask <支架掩膜.json> --budget-ledger <原任务账本.json> \
  --overlay outputs/build/tracer-continuous-clearance-20261211/install/setup.bash \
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
不得将旧图当作当前曝光；推理结果带原曝光位姿单独提交。持续缺帧仍停止；雷达定位/碰撞看门狗和旧RGB-D避障模式不变。

位姿历史与匹配扫描使用同一个原子快照，`laser-scan.json`为兼容文件名的相对链接。
仅`front150_navigation`允许按序处理最多750ms的短暂积压，原时间戳不变；
运动仍须位姿≤200ms、碰撞扫描≤250ms。积压期间连续执行器发零速，地图/相机不发布旧数据，
新鲜数据到达才继续同一轮；过750ms或连续等待超过1秒则退出。
缺帧、配准失败、会话改变、时间倒退仍停止，严格档与原宽松档不启用等待。
`continuous.jsonl`的`waiting_for_fresh_pose`记录数据等待；旧格式快照仍可读取，
地图桥读后过期时仍立即重读一次并记录`snapshot_refreshes`。
