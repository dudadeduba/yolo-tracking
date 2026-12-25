# PX4 接管仿真

本机使用 PX4 v1.17、Gazebo X500、ROS 2 Humble 和课程 EGO。只在隔离网络中运行，含模拟解锁指令，禁止改接真机。采用固定目标、已知墙体点云、模拟遥控输入和 MAVLink 位置控制。没有验证 YOLO、VINS、D435i、XRCE 或课程实机桥接程序。

在本机复跑并生成独立回放

```bash
cd ~/Desktop/yolo_tracking/px4_rgbd_follow_v2/sim/sitl
source environment.sh
for scenario in takeoff switch loss wall; do bash run.sh "$scenario" || break; done
python3 report.py
```

直接打开 replay.html。依赖本机已构建的 ../.ego/install、PX4 tracking 构建、~/.local/uav-gz 和 ~/.venvs/uav-sitl。原始日志在 ../.ego/sitl-*/log。回放读取各场景最近通过脚本断言的一次记录，失败后旧文件会保留。

ULog 以模式槽变化到 nav_state 从 14 变 2 计时。拨杆测试同步停止设定值，断流测试则保持遥控器在 Offboard。位移为切换后到记录结束相对切换点的最大水平距离。墙距按机体中心计算。测试阈值仅用于仿真回归。早期独立试验 sitl-cpfcgzom 切换后出现数米漂移，原因未确定，模式切换成功不能保证悬停。

## Host_2 拆桨检查

1. 断电拆桨，固定机体，保持未解锁。先不要启动自动起飞或控制节点。
2. QGC 遥控器页面确认实体接收机输入、摇杆方向与模式通道。核对 COM_RC_IN_MODE、COM_RC_OVERRIDE、RC_MAP_FLTMODE、COM_FLTMODE*、COM_OF_LOSS_T 和 COM_OBL_RC_ACT。课程参数仅供对照。
3. 在飞行模式页逐档记录拨杆映射，核对实际模式反馈。定位有效时验证 Position 接管，定位不可靠时由熟练飞手确认已练习的备用模式。未满足 Offboard 进入条件时，单看通道变化无法验证接管。
4. 课程 ego_px4_offboard.cpp 在 TAKEOFF 会重新申请 Offboard。先在仿真中让手动退出锁定自动控制，禁止重试切模式和解锁，直到人工明确复位。再拆桨验证起飞和跟踪阶段均不会抢回控制。没有通过前不要装桨自主飞行。

## 移动目标和横穿障碍物

在上面的隔离仿真环境中运行，工作目录为 `px4_rgbd_follow_v2/sim/sitl`。需要 Gazebo Transport 和 Messages 开发库，首次运行会编译移动场景工具。两种场景均使用统一 launch 的 simulation 模式。

```bash
bash run.sh dynamic
bash run.sh late
python3 crossing_report.py
```

打开 [crossing.html](../px4_rgbd_follow_v2/sim/sitl/crossing.html) 切换和拖动回放。dynamic 从第 18 秒开始横穿，要求遮挡后再次跟踪并越过障碍物的横坐标。late 从第 21 秒开始横穿，回归检查拒绝规划后不再执行旧指令，最大水平位移小于 0.5 米。若规划器产生另一种结果，应查看本轮输出目录的 result.json，不能用旧回放判断新一轮是否通过。

Gazebo 通过 set_pose_vector 移动目标和有碰撞体的箱子。点云和目标可见性由设定位置计算，不包含传感器噪声、识别错误或身份混淆。统计从第 17 秒开始到第 46 秒模拟切换模式之前，距离按 PX4 估计中心和箱体设定边界计算，未扣除机身尺寸。停止时使用仿真位置保持，实机控制端尚未接入。

### 晚横穿复测差异

第一次晚横穿触发 PLANNER_REJECTED，保留为 late.json。加入新航点及失效时清空仿真缓存的逻辑后，复测未触发拒绝，未通过预期停车断言。保留 sitl-w2ezb_p_ 的原始 result.json 为 late_repeat.json，在回放中单列并检查恢复指标。两轮并非严格对照，无法由此判断差异原因。复测最小中心间距 0.446 米，不足以证明旋翼净空。应继续核查规划时序和独立制动条件。

## XRCE-DDS 控制交接回归

在项目根目录运行。需要本机已编译的 PX4 SITL、Gazebo、EGO，以及 `~/px4_ros_uxrce_dds_ws` 下的 Agent 和 PX4 1.17 消息库。脚本创建独立网络、PID 和共享内存环境，只允许回环网络。

```bash
bash px4_rgbd_follow_v2/sim/sitl/run.sh dds
```

[实验脚本](../px4_rgbd_follow_v2/sim/sitl/experiment.py) 用现有 MAVLink 仿真环境准备起飞和模拟遥控输入。初次低空试验未得到有效航向，交接被拒绝。回归场景先让仿真机完成磁航向对准，再回到跟踪高度。仿真使用理想光学观测、模拟点云和机体位姿，障碍物保持在路径外。这个场景只测试控制交接。

第 28 秒停止 MAVLink 位置设定值，改由 [ROS 2 适配器](../px4_rgbd_follow_v2/px4_link.py) 和 [隔离测试发布端](../px4_rgbd_follow_v2/sim/sitl/dds_check.py) 经 Micro XRCE-DDS UDP 发送位置与航向。输入取自通过跟随节点检查的 /tracking/reference。交接要求飞机已在空中、已解锁、处于 Offboard，遥控信号、定位和航向均有效。一次对齐 VINS 和 PX4 的水平原点及航向，并翻转高度方向。不提供自动解锁、重试切模式或自动起飞的接口。

第 36 秒隐藏目标，检查退出跟踪、固定位置参考和持续丢失锁定。第 44 秒模拟拨杆切至 Position，要求终止控制心跳与位置指令、消息计数不再增加。退出锁定只能通过新建会话重新交接。最后一行应有 `PASS dds`，通过后才会更新 [dds.json](../px4_rgbd_follow_v2/sim/sitl/dds.json)。核对记录时使用 rows 中的 dds 字段，output 只记录原仿真 MAVLink 发送开关。

[保护逻辑](../px4_rgbd_follow_v2/offboard_guard.py) 只在 TRACK 且参考有效时跟随，搜索阶段保持位置。定位失效、失去人工输入、飞控退出或状态过期时停止输出，实际后续动作由 PX4 配置决定。参考增量限制并不保证真实制动距离。未验证实机坐标对齐、串口时序、真实遥控拨杆和失联动作。机载部署包提供控制接口库。地面入口不实例化控制发布端，只有 ev-check 与 ev-preflight 向 PX4 转发视觉里程计。现场操作见[实飞验收清单](实飞验收.md)。

## 笔记本模式切换回归

在笔记本项目根目录执行 `bash px4_rgbd_follow_v2/sim/sitl/run.sh dds_laptop`。模拟飞手回到 Position 后保持模式通道不变，测试程序通过 DDS 请求 Offboard，再请求 Position。检查两次飞控回执及实际模式、退出锁定、目标消失时位置保持。仅用于隔离仿真，禁止直接在真机运行。笔记本命令和通信中断行为另由 `bash deploy/test_flight_ros.sh` 覆盖。

## 笔记本隔离复测命令

在项目根目录运行，逐项确认本轮终端输出 PASS。失败时不要用上次的 JSON 判定本轮结果。

| 命令 | 检查内容 |
|---|---|
| `bash px4_rgbd_follow_v2/sim/sitl/run.sh dds` | 已进入 Offboard 后的轨迹交接、目标消失和位置保持 |
| `bash px4_rgbd_follow_v2/sim/sitl/run.sh dds_pilot` | 模拟拨杆交接，切回 Position 后停止发指令 |
| `bash px4_rgbd_follow_v2/sim/sitl/run.sh dds_loss` | 在隔离环境结束模拟 Agent，检查失联动作 |
| `bash px4_rgbd_follow_v2/sim/sitl/run.sh dds_laptop` | 不动模式拨杆，检查笔记本切换及飞控回执 |
| `bash deploy/test_flight_ros.sh` | 用合成消息和本地管道验证控制、视觉转发和通信中断 |
| `python3 deploy/test_flight_services.py` | 用空载进程验证服务独立运行、拒绝重复启动及停止条件 |
