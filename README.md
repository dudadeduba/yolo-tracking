# 无人机视觉跟踪

现场测试按 [Host_2 两阶段地面测试任务书](任务书.md) 完成感知与规划、拆桨联调，再核对[实飞验收记录](docs/实飞验收.md)。

当前用万用表验证 YOLOv8n、ByteTrack、D435i 深度测距、VINS 定位和 EGO 路径规划。课程要求见 [task.txt](task.txt)，Host_2 的上板流程见 [部署说明](deploy/host2/README.md)。

**现阶段仅做地面联调。** 板端完整组合仍需实测。仿真中晚横穿障碍物的两次结果有差异，详见 [仿真记录](px4_rgbd_follow_v2/sim/sitl/README.md) 和 [交互回放](px4_rgbd_follow_v2/sim/sitl/crossing.html)。

## 万用表模型

仓库提供 [YOLOv8n PyTorch 权重](models/multimeter/best.pt)和 [RK3588 INT8 量化模型](deploy/build_v2/meter.rknn)。检测类别为 `multimeter`。公开版 PyTorch 权重已移除训练机的绝对路径。

首次克隆后，在项目根目录将权重放到电脑端脚本默认读取的位置。已有同名文件时保留本地版本。

```bash
mkdir -p runs/detect/multimeter2_yolov8n_aug/weights
cp -n models/multimeter/best.pt runs/detect/multimeter2_yolov8n_aug/weights/best.pt
```

**部署前准备**　仓库不含离线安装包。重新打包前需自行备好 `deploy/edge2/` 下的 `px4_msgs_1.17.tar.gz`、`librknnrt.so` 和 `wheels/`，以及 `deploy/build_v2/sample.jpg` 万用表自检样图。依赖文件名可参考 [Edge2 校验清单](deploy/edge2/SHA256SUMS)。板端 ByteTrack 使用经过适配的 Ultralytics 跟踪代码，保留[原许可](deploy/host2/bytetrack/LICENSE)。

## 常用入口

以下命令各自独立，在项目根目录执行。

| 用途 | 命令 |
| --- | --- |
| D435i 接笔记本录制 RGB | `~/yolo-env/bin/python record_RGB.py` |
| 本机跟踪单元测试 | `(cd px4_rgbd_follow_v2 && ~/yolo-env/bin/python -m unittest discover)` |
| 本机 ROS 2 与 EGO 接口测试 | `bash px4_rgbd_follow_v2/sim/test_follow_ros.sh` |
| 隔离环境中验证 PX4 控制交接和退出 | `bash px4_rgbd_follow_v2/sim/sitl/run.sh dds` |
| 重新打包 Host_2 程序 | `bash deploy/pack_host2.sh` |
| 连上 Host_2 后上传并离线自检 | `bash deploy/upload_host2.sh` |

## 文件位置

| 目录 | 内容 |
| --- | --- |
| [px4_rgbd_follow_v2/](px4_rgbd_follow_v2/) | 跟踪、测距、世界坐标转换、轨迹检查和仿真 |
| [deploy/](deploy/) | 模型转换、板端代码及部署和联调脚本 |
| [training/](training/) | 训练脚本。复训需要本地数据和上一轮万用表初始权重 |
| [tools/](tools/) | 早期独立测试脚本 `webcam_track.py` 和 `test_PX4.py` |
| [docs/](docs/) | [实飞验收记录](docs/实飞验收.md)和[早期跟踪计划](docs/tracking.txt) |

本地的 `videos/`、`datasets/`、`runs/` 和 `reference/` 分别存放录像、数据集、训练输出和外部源码。它们与课程指导书、报告模板、设备照片和运行日志均未纳入仓库。
