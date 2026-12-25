# 基于 D435i、RK3588 和 PX4 的无人机视觉跟踪

项目用单个万用表验证无人机对移动目标的持续跟踪。机载板运行 YOLOv8n、ByteTrack、VINS 和 EGO，笔记本通过 SSH 请求切换控制模式，飞手负责人工起降和应急接管。仓库中的模型只识别 `multimeter`。课程目标见 [task.txt](task.txt)。

## 参考文档

| 要做的事                                 | 打开文档                                                                             |
| ---------------------------------------- | ------------------------------------------------------------------------------------ |
| 在电脑上检查识别、目标锁定和深度         | [D435i 桌面测试](桌面测试.md)                                                         |
| 采集待标注图像、检查相机和 VINS 并行性能 | [联合测速](联合测速.md)                                                               |
| 验证滤波、遮挡恢复与 EGO 跟随点          | [跟踪仿真](跟踪仿真.md)                                                               |
| 安装到 Host_2，按秒完成两阶段地面测试    | [地面测试任务书](任务书.md)                                                           |
| 复测持续定位、后台服务和 SSH 控制        | [机载部署](机载部署.md) · [持续定位与控制](机载部署.md#flight)                        |
| 验收定点交接、低速跟踪、遮挡停车         | [实飞验收清单](实飞验收.md)                                                           |
| 复现模式切换、断链和障碍物横穿场景       | [隔离仿真说明](PX4仿真.md) · [横穿回放](../px4_rgbd_follow_v2/sim/sitl/crossing.html) |

## 数据与控制流程

1. D435i 提供彩色图像和对齐深度。YOLOv8n 检测万用表，ByteTrack 维持目标 ID，深度估计模块计算相对位置。
2. VINS 提供机体位姿。[跟随节点](../px4_rgbd_follow_v2/follow_node.py)将目标转换到世界坐标系，滤波后生成跟随点。EGO 结合点云规划轨迹。
3. [机载控制程序](../deploy/host2/flight_runtime.py)检查定位、遥控器和轨迹状态。交接成功后，通过 Micro XRCE-DDS 向 PX4 发送位置和航向参考。定位服务独立运行，退出跟踪后仍可继续提供视觉里程计。

## 首次使用

以下命令在笔记本项目根目录执行。开发环境为 Ubuntu 22.04 和 ROS 2 Humble。示例使用本地 Python 环境 `~/yolo-env`，桌面识别需要 Ultralytics、OpenCV、NumPy 和 RealSense Python 接口。

仓库提供 [PyTorch 权重](../models/multimeter/best.pt)和 [RK3588 INT8 模型](../deploy/build_v2/meter.rknn)。首次克隆后，用 `mkdir -p` 创建桌面识别脚本默认读取权重的目录，已有目录会保留。再用 `cp -n` 将仓库中的 `best.pt` 复制进去，目标位置已有同名权重时会跳过复制。

```bash
mkdir -p runs/detect/multimeter2_yolov8n_aug/weights
cp -n models/multimeter/best.pt runs/detect/multimeter2_yolov8n_aug/weights/best.pt
```

| 用途                               | 命令                                                                      |
| ---------------------------------- | ------------------------------------------------------------------------- |
| 在笔记本上预览 D435i 彩色画面。按 `r` 开始或停止录像，按 `q` 退出。原始彩色视频保存到 `videos/`，格式为 MP4 | `~/yolo-env/bin/python record_RGB.py`                                   |
| 查看万用表检测框、锁定 ID、滤波后的深度和相对位置。按 `r` 重新选目标，按 `q` 退出。速度和偏航指令仅供预览，不连接飞控 | `~/yolo-env/bin/python px4_rgbd_follow_v2/check_multimeter.py`          |
| 在跟踪模块目录中自动查找并运行单元测试，检查测距、目标锁定、坐标转换和控制逻辑。全部通过时显示 `OK` | `(cd px4_rgbd_follow_v2 && ~/yolo-env/bin/python -m unittest discover)` |
| 在隔离的 ROS 2 环境中模拟目标移动和丢失，检查 EGO 能否根据跟随点生成轨迹，并在进入 `HOLD` 后停止输出旧轨迹 | `bash px4_rgbd_follow_v2/sim/test_follow_ros.sh`                        |
| 用模拟的 ROS 2 消息测试自动控制交接，检查目标丢失、定位中断、SSH 断连或飞控拒绝切换时的处理 | `bash deploy/test_flight_ros.sh`                                        |
| 用本机临时服务检查能否阻止重复启动和模拟空中停服，并验证单独停止跟踪后定位仍在运行 | `python3 deploy/test_flight_services.py`                                |
| 在 PX4/Gazebo 仿真中保持遥控器模式开关不动，由笔记本请求从 Position 切到 Offboard 再切回，核对飞控回执和实际模式 | `bash px4_rgbd_follow_v2/sim/sitl/run.sh dds_laptop`                    |

ROS 2 和仿真测试还需要本地消息包、课程工作空间或已编译的仿真环境，详见[仿真说明](PX4仿真.md)。可查看[笔记本切换模式的仿真记录](../px4_rgbd_follow_v2/sim/sitl/dds_laptop.json)。

## Host_2 部署

打包前准备好 `deploy/edge2/` 下的 `px4_msgs_1.17.tar.gz`、`librknnrt.so` 和 `wheels/`，以及万用表自检样图 `deploy/build_v2/sample.jpg`。依赖文件名见 [Edge2 校验清单](../deploy/edge2/SHA256SUMS)。机载板需装好课程工作空间。板端适配的 ByteTrack 保留 [Ultralytics 原许可](../deploy/host2/bytetrack/LICENSE)。

| 顺序 | 命令                             | 用途                                   |
| ---- | -------------------------------- | -------------------------------------- |
| 1    | `bash deploy/pack_host2.sh`    | 在笔记本上打包 RKNN 模型、跟踪代码、配置和依赖，在 `deploy/build_v2/` 生成 `host2.tar.gz` 和 SHA256 校验文件 |
| 2    | `bash deploy/field.sh install` | 通过 SSH 上传并校验部署包，在板端运行 RKNN 样图推理和 ByteTrack 自检，切换到新版本。看到 `PASS install` 后再编译 |
| 3    | `bash deploy/field.sh build`   | 在 Host_2 上为当前版本编译 EGO 规划器和轨迹服务。每次重新安装后执行一次，看到 `PASS build` 即编译完成 |

断电拆桨后再上电，按[任务书](任务书.md)逐项检查。`field.sh` 只做地面联调，其中 `ev-check` 检查移动机体时 VINS 与 PX4 的位移方向和幅度是否一致，`ev-preflight` 检查静止漂移和飞控自检状态。两项都会向 PX4 发送真实视觉里程计。测试日志保存在 `deploy/logs/field/`。

## 笔记本控制

**下列命令会影响真机，按[实飞验收清单](实飞验收.md)分轮操作。** 先完成新版拆桨复测和硬件在环验证。飞手始终保持实体遥控器在线。

| 输入位置     | 指令                                   | 作用                                                       |
| ------------ | -------------------------------------- | ---------------------------------------------------------- |
| 笔记本终端   | `bash deploy/flight.sh start hold`   | 启动 D435i、VINS 和定点控制服务，开始向 PX4 转发视觉里程计。此时仍由飞手控制，无需摆放万用表 |
| 笔记本终端   | `bash deploy/flight.sh start follow` | 与上一项二选一。启动持续定位，同时运行 YOLO、ByteTrack 和 EGO，识别万用表并规划跟随轨迹，等待飞手交接 |
| 笔记本终端   | `bash deploy/flight.sh status`       | 查看各服务是否运行、定位是否转发及 PX4 当前模式。交接前确认 `FORWARDING` 和 `READY`，跟踪时还要确认 `follow` 为 `TRACK` |
| 笔记本终端   | `bash deploy/flight.sh auto`         | 飞手稳定悬停且显示 `READY` 后，请求切换到 Offboard。看到 `PX4 confirmed Offboard` 和 `nav=14` 后确认交接成功，保持终端开启 |
| 自动控制终端 | `status`                             | 在当前会话中查看控制状态、飞控模式 `nav` 和跟踪状态 `follow`，用于确认程序正在跟随还是保持位置 |
| 自动控制终端 | `cancel`                             | 请求停止跟随并保持当前位置。用 `status` 确认进入 `HOLD`。控制权仍在程序，本轮无法恢复跟随 |
| 自动控制终端 | `manual`                             | 请求切回 Position。确认 `PX4 confirmed Position`、`nav=2` 和 `EXIT` 后，由飞手操控降落 |
| 笔记本终端   | `bash deploy/flight.sh stop`         | 仅在落地上锁后执行。脚本先检查 PX4 遥测，再关闭本轮控制、跟踪和定位服务，停止向飞控发送视觉里程计 |

每轮只允许一次交接。SSH 中断或模式未确认时，飞手立即按预案接管。**空中禁止执行 `stop`。**

## 仓库范围

[跟踪与仿真](../px4_rgbd_follow_v2/) · [部署与联调](../deploy/) · [训练脚本](../training/) · [独立工具](../tools/) · [早期跟踪计划](tracking.txt)

仓库不包含原始录像、数据集、训练输出目录、第三方源码仓库、课程指导书、设备照片、运行日志和离线安装包。复训需要本地数据及上一轮万用表权重。
