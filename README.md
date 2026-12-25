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

仓库提供 [PyTorch 权重](../models/multimeter/best.pt)和 [RK3588 INT8 模型](../deploy/build_v2/meter.rknn)。首次克隆后将公开版权重复制到桌面脚本的默认路径。已有同名文件时保留本地版本。

```bash
mkdir -p runs/detect/multimeter2_yolov8n_aug/weights
cp -n models/multimeter/best.pt runs/detect/multimeter2_yolov8n_aug/weights/best.pt
```

| 用途                               | 命令                                                                      |
| ---------------------------------- | ------------------------------------------------------------------------- |
| D435i 接笔记本录制彩色视频         | `~/yolo-env/bin/python record_RGB.py`                                   |
| 接相机预览识别和测距，不连接飞控   | `~/yolo-env/bin/python px4_rgbd_follow_v2/check_multimeter.py`          |
| 运行跟踪与控制单元测试             | `(cd px4_rgbd_follow_v2 && ~/yolo-env/bin/python -m unittest discover)` |
| 验证 ROS 2 与 EGO 接口             | `bash px4_rgbd_follow_v2/sim/test_follow_ros.sh`                        |
| 用合成消息验证控制交接与故障处理   | `bash deploy/test_flight_ros.sh`                                        |
| 检查后台服务互斥和停止条件         | `python3 deploy/test_flight_services.py`                                |
| 在 PX4/Gazebo 中复测笔记本切换模式 | `bash px4_rgbd_follow_v2/sim/sitl/run.sh dds_laptop`                    |

ROS 2 和仿真测试还需要本地消息包、课程工作空间或已编译的仿真环境，详见[仿真说明](PX4仿真.md)。可查看[笔记本切换模式的仿真记录](../px4_rgbd_follow_v2/sim/sitl/dds_laptop.json)。

## Host_2 部署

打包前准备好 `deploy/edge2/` 下的 `px4_msgs_1.17.tar.gz`、`librknnrt.so` 和 `wheels/`，以及万用表自检样图 `deploy/build_v2/sample.jpg`。依赖文件名见 [Edge2 校验清单](../deploy/edge2/SHA256SUMS)。机载板需装好课程工作空间。板端适配的 ByteTrack 保留 [Ultralytics 原许可](../deploy/host2/bytetrack/LICENSE)。

| 顺序 | 命令                             | 用途                                   |
| ---- | -------------------------------- | -------------------------------------- |
| 1    | `bash deploy/pack_host2.sh`    | 本地生成部署包及校验文件               |
| 2    | `bash deploy/field.sh install` | 连接 Host_2 后上传、自检并切换到新版本 |
| 3    | `bash deploy/field.sh build`   | 为当前版本编译 EGO 规划器和轨迹服务    |

断电拆桨后再上电，按[任务书](任务书.md)逐项检查。`field.sh` 只做地面联调，其中 `ev-check` 和 `ev-preflight` 会发送真实视觉里程计。测试日志保存在 `deploy/logs/field/`。

## 笔记本控制

**下列命令会影响真机，按[实飞验收清单](实飞验收.md)分轮操作。** 先完成新版拆桨复测和硬件在环验证。飞手始终保持实体遥控器在线。

| 输入位置     | 指令                                   | 作用                                                       |
| ------------ | -------------------------------------- | ---------------------------------------------------------- |
| 笔记本终端   | `bash deploy/flight.sh start hold`   | 启动持续定位和定点服务                                     |
| 笔记本终端   | `bash deploy/flight.sh start follow` | 启动持续定位、识别和规划，与上一项二选一                   |
| 笔记本终端   | `bash deploy/flight.sh status`       | 查看定位、飞控模式和交接条件                               |
| 笔记本终端   | `bash deploy/flight.sh auto`         | 人工稳定悬停且显示 `READY` 后请求 Offboard，保持终端开启 |
| 自动控制终端 | `status`                             | 查看当前控制状态                                           |
| 自动控制终端 | `cancel`                             | 停止跟随并保持位置，控制权仍在程序                         |
| 自动控制终端 | `manual`                             | 请求返回 Position，确认飞控回报后由飞手操作                |
| 笔记本终端   | `bash deploy/flight.sh stop`         | 仅在落地上锁后关闭服务和视觉定位                           |

每轮只允许一次交接。SSH 中断或模式未确认时，飞手立即按预案接管。**空中禁止执行 `stop`。**

## 仓库范围

[跟踪与仿真](../px4_rgbd_follow_v2/) · [部署与联调](../deploy/) · [训练脚本](../training/) · [独立工具](../tools/) · [早期跟踪计划](tracking.txt)

仓库不包含原始录像、数据集、训练输出目录、第三方源码仓库、课程指导书、设备照片、运行日志和离线安装包。复训需要本地数据及上一轮万用表权重。
