# Host_2 万用表联测

笔记本切换到 Host_2 后，在项目根目录执行以下命令。第一次上传只做离线检查。需使用已保存的 edge2-host_2 SSH 主机密钥。

```bash
bash deploy/upload_host2.sh
```

脚本校验压缩包和板端文件，在 ~/yolo_tracking/meter.XXXXXXXX 独立安装。用样图测试 NPU、ByteTrack 和模拟深度，检查课程工作空间。MISSING 表示对应工作空间或包需要另行处理。自检成功后更新 meter-current 软链接。板端依赖系统 Python 3.10、NumPy、OpenCV、PyYAML、ROS 2 Humble 和课程工作空间。ARM64 Lite2、运行库和 lap 随包提供。

相机接到机载板 USB 3，课程相机和 VINS 进程已退出时，可在笔记本执行 30 秒联测。已有进程占用时脚本退出。测试会重置相机，启动一个 RealSense 驱动和独立的课程 VINS 实例。保持万用表清晰可见，按课程方法完成 VINS 初始化。

```bash
bash deploy/upload_host2.sh joint
```

在板端也可执行 bash ~/yolo_tracking/meter-current/board.sh joint。每轮新建 sessions/test.XXXXXXXX，joint.csv 的 locked_id 是锁定编号，只有 state 为 OK 的记录提供有效测距。坐标原点为彩色相机，单位米，z_m 向前，right_m 向右，down_m 向下。笔记本终端日志在 deploy/logs 下。

ByteTrack 使用 Ultralytics 8.4.216 的跟踪核心，保留 AGPL-3.0 许可文件。替换了日志与坐标转换依赖，使用 NumPy 和 LAP 处理水平框匹配。高分门槛 0.35，低分门槛 0.10。与电脑共用重叠框过滤、连续三帧确认和短时换 ID 后的几何与深度检查。长时间丢失、严重重叠或断流可能需要重新运行联测。ID 不保证物理身份。


笔记本重建时在项目根目录用 ~/rknn-export-env/bin/python 依次运行 deploy/export_meter.py、deploy/verify_meter.py、deploy/build_rknn.py，最后执行 bash deploy/pack_host2.sh。直接使用已有包无需重建。

## 跟随点预览和 EGO 接口

电脑端在项目根目录运行隔离测试。使用 ROS 2 Humble、模拟的目标框和深度、带安装偏移的 TF、固定机体、移动目标、墙体点云，以及本地打过 sim/ego_sim.patch 的课程 EGO。脚本在私有网络中将预览话题映射为 /goal_pose，检查轨迹、遮挡、丢失和复位。日志位于 px4_rgbd_follow_v2/sim/.ego/follow_interface.log。

```bash
bash px4_rgbd_follow_v2/sim/test_follow_ros.sh
```

Host_2 地面联测使用 ROS 域 32。原有 joint 模式没有启动世界坐标桥和点云，单独运行无法生成跟随点。新模式复用已运行的课程相机、VINS、坐标桥和 ego_cloud_bridge。需要同时开启 640×480 彩色、对齐彩色深度、双目红外、IMU、彩色内参及用于建图的点云。确认课程桥接参数 publish_to_px4 为 false，飞控控制节点未运行。先检查下表输入。板端在两个终端依次运行以下命令。

```bash
bash ~/yolo_tracking/meter-current/board.sh preview
```

```bash
bash ~/yolo_tracking/meter-current/board.sh observe
```

observe 只订阅已有相机及 VINS 流，预热后采样 30 秒。preview 持续运行，默认只生成预览。域 32 下可以用 ros2 topic echo 查看下列输出。超时锁定后重新开始观测时调用 ros2 service call /tracking/reset std_srvs/srv/Trigger '{}'。复位仅清除世界坐标滤波状态，若 ByteTrack 锁定失效需重新启动 observe。

| 话题 | 内容 |
| --- | --- |
| /tracking/target_camera | PointStamped。彩色图像原始采集时间、camera_color_optical_frame、米，向右、下、前为正。z 为 0 表示无目标，-1 表示强制复位，-2 表示深度不可用，负值禁止作为空间坐标使用。 |
| /tf 和 /tf_static | 课程桥发布 vins_world → base_link_vins → camera_link，RealSense 补齐到 camera_color_optical_frame。按采样时间查完整变换。安装角和偏移由 TF 提供。 |
| /ego/odometry | Odometry，vins_world 下的 base_link_vins 位姿。 |
| /ego/depth_cloud_world | PointCloud2，带采样时间的 vins_world 障碍点云。 |
| /tracking/target_world 和 /tracking/filtered_world | PointStamped，原始及滤波后的目标。水平位置和速度使用常速度卡尔曼模型，高度保持最近一次接受的测量。搜索中预测位移上限 0.9 米。 |
| /tracking/goal_preview | PoseStamped，世界坐标系动态观察点。默认水平距离 2.2 米，distance_m 可配。课程 EGO 固定高度 1 米且只读取目标位置。姿态表示期望朝向，未闭环控制机头。 |
| /tracking/state 和 /tracking/goal_valid | String 和 Bool。候选点有效性只表示上游跟踪状态，不能作为路径可执行的证明。 |
| /tracking/ego_status | monitor_ego:=true 时依赖 quadrotor_msgs，检查 /drone_0_planning/pos_cmd 的编号和时间。新轨迹可能来自自动重规划，无法严格证明与某次航点一一对应。 |

目标通过三次观测后进入 TRACK。每 0.2 秒评估一次环绕目标的 48 个点，检查终点附近 0.45 米和观察视线。正常情况下航点至少间隔 1 秒且变化达到 0.25 米才更新。遮挡先预测，0.35 秒后进入 SEARCH，持续丢失超过 3 秒锁定 HOLD。相机、位姿或 TF 超时 0.4 秒，点云过期 0.5 秒。只有可见点云被用于候选筛选，未知空间和全路径可行性仍需由规划和执行模块检查。

**遮挡恢复范围**　仿真直接向世界坐标跟踪器提供光学观测，能测试约 1.5 秒遮挡后的重新跟踪。真实相机链路还要通过 ByteTrack 身份检查。当前距上一次成功关联超过 0.8 秒会锁定并要求重新确认，世界坐标层的 3 秒上限不会延长这个窗口。实测时分别记录短遮挡恢复和长遮挡停止。

## 一键地面联调

完成上传和离线自检后，SSH 登录 Host_2。保持拆桨、未解锁，先退出课程相机、VINS 和控制进程。以下命令在板端执行。

```bash
cd ~/yolo_tracking/meter-current
bash board.sh build-planner
bash board.sh stack full
```

每次更新部署包后编译一次。需要已编译的课程工作空间、patch 和 colcon。编译脚本复制 plan_manage 并应用两个补丁，原课程目录保持不变。补丁不匹配时先核对课程版本。full 使用本机 ROS 域 93，统一启动 D435i、VINS、位姿与点云桥、检测跟踪、跟随节点和修改后的 EGO。关闭向 PX4 发布位姿，不启动飞控控制桥或 Agent。观测默认 300 秒，支持 METER_SECONDS=60 bash board.sh stack full，数据在 sessions/stack.XXXXXXXX。板端完整组合仍待实测。

若域 32 已有相机、VINS、TF 和世界点云，可改用 `bash board.sh stack preview`。它只启动观测和跟随节点，不启动规划器。以下检查命令用于 full 模式的另一个板端终端。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1
ros2 topic echo /tracking/state
# Ctrl+C 结束上一个检查，再查轨迹
ros2 topic hz /tracking/reference
```

/tracking/heading 给出朝向目标的期望航向，变化率上限 0.65 rad/s。/tracking/decision 回传航点时间戳和轨迹编号。跟随节点只将匹配且有效的轨迹位置和航向组合成 /tracking/reference。首次等待超过 2 秒、命令中断超过 0.25 秒或规划器拒绝时，停止参考输出，发送 /tracking/cancel 并锁定。排查后可用 `ros2 service call /tracking/reset std_srvs/srv/Trigger '{}'` 复位跟随节点。该操作不清除检测端身份锁定。

没有参考输出时，执行端必须自行停止跟随并处理制动。不能直接用原始 pos_cmd 或 goal_valid 驱动飞机。这里只做规划验证。

## 第二阶段地面检查

笔记本运行 bash deploy/field.sh 加 rc、shadow、ev-check 或 ev-preflight，按项目根目录《任务书.md》中的第二阶段操作。rc 只检查实体拨杆，shadow 只记录北东地坐标预览。后两项会向域 32 的现有 Agent 发送视觉里程计，必须先断电拆桨，测试期间保持未解锁。域 93 的课程桥只生成 /tracking/vision_input，地面程序校验后转发。测试结束时会停止视觉输入。所有现场命令均不发送控制心跳、轨迹、解锁和模式请求。

PX4 专用消息包独立编译，不修改课程工作空间。PositionOutput 与 PilotHandoff 是供集成使用的库，现场测试不实例化控制发布端。真实飞行前仍需完成持续定位、控制进程生命周期及接管验证。
