# Host_2 桌面联合测速

这是 30 秒的单万用表测试。先让飞机落地、保持未解锁并拆桨，确认不再依赖原有定位。连接 Host_2 后在笔记本项目根目录执行以下命令。

```bash
bash deploy/test_edge2.sh --joint --reuse bench.NkLZbx3X
```

如板端原目录已删除，改用 `bash deploy/test_edge2.sh --joint` 完整上传。每次在新的 ~/yolo_tracking/bench.* 下运行。测试会结束课程 d435i_vins_apriltag 会话中的指定窗口，并对匹配课程路径的残留相机、定位、桥接节点请求退出。若仍有冲突则退出。它不会自动重启旧会话。需恢复课程实验时，按同学原本的启动方法操作，指导书 3.7 节使用 `cd ~/d435i_vins_px4_uav && ./start_d435i_vins_apriltag_tmux.sh start`，恢复前核对板端原脚本串口及波特率。

## 测试流程

1. 在板端复制课程 VINS 配置和左右相机标定文件到此次的 vins-output，使用新目录保存结果。课程工作空间和标定原件保持不变。
2. 启动单个 RealSense ROS 2 驱动，使用域 32 和 d435i_joint.yaml。双目红外、RGB 和对齐深度均为 640×480、30 Hz，沿用课程的 IMU 设置。确认红外投射器已关闭，保持场景光线充足、背景有纹理。
3. 启动 VINS，按实验课方法完成定位初始化。摆放一个万用表，先保持约 1.5 米，再缓慢移动。预热 10 帧后连续测速。测试不启动新的飞控桥接、AprilTag、跟踪控制或避障程序。
4. 终端每秒显示累计处理速率、框数和光轴深度。正常退出时停止此次启动的 VINS 和相机。笔记本的 deploy/logs/Host_2_*.log 保存输出，板端目录保存 camera.log、vins.log、joint.csv。没有记录原始图像。

## 看哪些结果

- ROS unique Hz 按消息时间戳去重。检查 rgb、depth、left、right、imu 是否持续更新，odom 或 pose 是否有输出。实际定位精度还需另测。
- Processed 是实际完成推理的不同 RGB-D 帧对数每秒。detected 表示至少有一个框且未过期。valid single-meter depth 要求单目标且测距连续有效。三者均不等同于 ByteTrack 的跟踪 ID 更新频率。
- 彩色与对齐深度消息时间差最多 15 ms，推理忙时保留最新帧。arrival_to_result_ms 从较早的 ROS 回调到结果完成，不含相机曝光和上游驱动延迟。joint.csv 的 right_m、down_m 以相机为原点，未结合飞控姿态。
- 若出现 No recent VINS output，先检查 vins.log 与初始化条件。若缺流，查看 camera.log 及终端 stream counts。红外图像不能替代彩色图，未对齐的深度不能用于此测试。

## 可选的多框复核

在笔记本运行 `bash deploy/test_edge2.sh --joint --samples --reuse bench.NkLZbx3X`。正式测速开始后约第 2、12、22 秒各取一张彩色图，测速结束后通过本次 SSH 连接传回笔记本。脚本用本地 best.pt 在同一画面推理，图片与两套检测框 JSON 保存到 deploy/logs/Host_2_*_samples/。坐标依次是左上角 x、y、宽、高，单位为原图像素。默认不带 --samples 时只记录数值。

## 联测时采集待标注图片

在项目根目录运行 `bash deploy/test_edge2.sh --joint --collect --reuse bench.NkLZbx3X`。正式测速的 30 秒内按约 3 帧/秒保留未经画框的彩色图，包含无框和多框帧。最多 90 张，板端暂存在内存中，计时结束后统一编码传回。等待终端显示 Saved RGB frames 再切网。笔记本保存至 `datasets/multimeter/to_label/Host_2_日期_时间/`。只选择 PNG 上传标注，predictions.jsonl 记录模型预测供复查。若整场没有可用测距，脚本仍会先传回图片，再报告测距失败。中途断连可能丢失尚未传回的图片。
