# D435i + YOLOv8n + 9-point depth + PX4 follower (v2)

> **Educational prototype.** Does not implement obstacle avoidance. Do not fly before PX4 SITL, a no-prop verification, RC/mode takeover, validated optical-flow/ToF estimates, timeouts and an appropriate protected venue. Never assume 0 velocity instantly stops a drone.

## 万用表桌面测试

在项目根目录运行，使用现有 multimeter YOLOv8n 的 best.pt、类别 0 和 ByteTrack。只需 D435i，脚本不连接飞控，也没有发送指令的选项。CSV 参数可省略，指定时需使用新文件名。

```bash
~/yolo-env/bin/python px4_rgbd_follow_v2/check_multimeter.py --csv bench.csv
```

- 先让目标单独出现。首帧有多个已分配 ID 的目标时选置信度最高者。绿色为选中框，橙色为其他框。按 R 清除锁定和测距历史，下一帧重新选择。按 Q 或 Esc 退出。
- 丢失时输出零值，只有原 ID 返回且连续三帧有效才恢复。新 ID 不会自动接管。若两框交集达到较小框面积的一半，暂停至按 R。普通 follow_demo 无手动重选，遇此情况需重新启动。ByteTrack 仍可能在遮挡中交换 ID，没有外观身份验证。
- 使用支架固定相机，默认水平。下倾时传入实测的 `--camera-down-deg`。以相机为原点，Forward、Right、Down 分别向前、右、下为正，单位米。Z 是光轴深度。对照卷尺时以镜头至目标表面的前向距离为准。控制距离取原始和滤波前向距离较小值。
- 水平居中放在 3 m，稳定后预期前进 0.20 m/s、偏航 0。在 2.2 m 居中时应全零。在 1.5 m 以内禁止前进和偏航。在 3 m 处左移应负偏航、右移应正偏航，偏角达到 13° 时只转向。左右和上下速度始终为零。
- 加入第二个万用表，再移走原目标，检查锁定 ID 和零输出。用无效深度、遮挡和距离突变检查拒绝原因。CSV 每个预览到的新推理帧写一行，时间为主机单调时钟。没有用 PX4 姿态补偿，不能从此测试推断实飞效果。

## Files

- `follow_core.py`: camera-independent proportional controller (forward + yaw; no automatic reverse/sideways motion).
- `depth_estimator.py`: nine small patch medians, depth clustering, jump rejection, EMA, 3-frame warm-up.
- `follow_demo.py`: D435i capture, YOLO prediction, 9-point depth estimate, and opt-in MAVSDK Offboard link.
- `test_controller.py`, `test_depth.py`: algorithm tests without camera, GPU or flight controller.

## Installation

Use the existing Python environment that runs your Ultralytics `best.pt` or exported `best_rknn_model/`. On the RK3588S2 ensure RealSense SDK/`pyrealsense2` and `numpy` are installed. ARM64 librealsense availability depends on the board image. Only for Offboard also install:

```bash
python3 -m pip install mavsdk-grpc
```

`mavsdk` v4 uses a different native Python API. This example explicitly uses `mavsdk_grpc`.

## Order of operation

```bash
# 1: no camera or PX4 required
python3 -m unittest discover -p 'test_*.py' -v
python3 follow_demo.py --mode simulate --duration 10

# 2: camera + model; NEVER sends drone commands
python3 follow_demo.py --mode vision \
  --model /absolute/path/to/best_rknn_model \
  --target-class 0 --target-distance 2.2 \
  --camera-down-deg 10 --duration 60

# 3: Only after SITL & no-prop checks and an independent takeover plan.
# Test using an ALREADY airborne PX4 SITL with proper local estimates.
python3 follow_demo.py --mode offboard --enable-flight \
  --model /absolute/path/to/best_rknn_model \
  --mavlink udpin://0.0.0.0:14540 --duration 15
```

No automatic arm, takeoff or landing. For a real board, replace the MAVLink endpoint with the *actual tested* physical connection. Do not share a UART between mavlink and micro XRCE-DDS.

## Depth algorithm

For a bounding box `(x1,y1,x2,y2)`, sample X fractions `(0.25, 0.50, 0.75)` and Y fractions `(0.25, 0.40, 0.55)`. Each point takes the median of nonzero, in-range raw Z16 pixels in a 3×3 patch. Find clusters of ≥3 agreeing patch medians, initially prefer the nearest supported cluster, then prefer a cluster close to prior reliable depth. Reject sudden >0.35m jumps within 0.65s. Reset depth history after 0.65s without a consistent cluster. Repeated large jumps stay rejected. Apply EMA with α=0.3. Do not follow until 3 consecutive good measurements. Return no target on failed depth or YOLO detection.

**Limitations:** A different nearer object can appear as the nearest cluster; 9 points do not guarantee robot/background discrimination. A close obstruction and a true target may be inseparable without a mask/semantic segmenter. Avoid flying in environments with occlusions and obstacles. Test with known physical distances and ensure target body patches are sampled.

## Offboard 审查遗留问题

当前 Offboard 示例未验证实飞。等待视觉就绪和发送初始零值期间，进模式前未重新核验飞行状态。遥测订阅中断后可能继续使用旧值，且人工切走模式后 finally 仍会调用 stop，可能干扰接管。桌面脚本不会进入该路径。

## Notes on geometry and timing

- RGB bounding boxes refer to the color camera. Align depth to color with `rs.align(rs.stream.color)` first; raw depth Z16 must be multiplied by sensor depth scale.
- Camera optical-axis Z is not automatically horizontal distance. `--camera-down-deg` only makes a *fixed mount tilt approximation*: PX4 flight pitch/roll, full camera extrinsics and latency are NOT yet included. Calibrate before flight.
- Camera capture timestamp is host monotonic time immediately after `wait_for_frames()`, before alignment, not compensated sensor exposure time.
- FPS throughput can be limited by alignment, NPU inference, Python runtime or display. The 9×3×3 NumPy sampling is low CPU cost; measure on the board.
- If the image is stale / no valid depth, output zero active follow velocity; PX4 velocity estimate, braking, mode switches and RC safety are needed for safe flight.
- PX4 needs proper state estimates to use MAVLink Offboard. Code deliberately requires `is_local_position_ok` to make exiting to HOLD conservative; a velocity-only optical-flow estimator may need revised PX4 behavior and checks.
- `mavsdk-grpc` resends recent setpoints. If the process wedges but the native server stays alive, an independent PX4 failsafe is essential; Python-level checks are not a certified watchdog.

References:
- https://docs.px4.io/main/en/flight_modes/offboard
- https://github.com/mavlink/MAVSDK-Python/blob/main/examples/offboard_velocity_body.py
- https://mavsdk.mavlink.io/v4/en/python/migration.html
- https://github.com/realsenseai/librealsense/blob/master/wrappers/python/examples/align-depth2color.py
