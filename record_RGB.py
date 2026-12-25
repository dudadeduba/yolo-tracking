
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import pyrealsense2 as rs

# ===== 配置 =====
WIDTH = 1280
HEIGHT = 720
FPS = 30
SAVE_DIR = Path("videos")
SAVE_DIR.mkdir(exist_ok=True)

# ===== 启动 RealSense =====
pipeline = rs.pipeline()
config = rs.config()
config.enable_stream(
    rs.stream.color, WIDTH, HEIGHT, rs.format.bgr8, FPS
)

writer = None
record_start = None
frame_count = 0
output_path = None
started = False


def stop_recording():
    global writer, frame_count

    if writer is None:
        return

    writer.release()
    writer = None

    elapsed = time.monotonic() - record_start
    actual_fps = frame_count / elapsed if elapsed > 0 else 0

    print(f"\n录像已保存: {output_path}")
    print(f"录制时间: {elapsed:.1f} 秒")
    print(f"录制帧数: {frame_count}")
    print(f"实际平均采集速度: {actual_fps:.1f} FPS")


try:
    pipeline.start(config)
    started = True

    print("D435i 摄像头启动成功")
    print("R: 开始/停止录像")
    print("Q: 退出程序")

    while True:
        frames = pipeline.wait_for_frames()
        color_frame = frames.get_color_frame()

        if not color_frame:
            continue

        image = np.asanyarray(color_frame.get_data())
        image = np.ascontiguousarray(image)

        # 保存原始图像，不包含预览文字
        if writer is not None:
            writer.write(image)
            frame_count += 1

        # 显示画面
        preview = image.copy()

        if writer is not None:
            elapsed = time.monotonic() - record_start

            cv2.circle(preview, (25, 30), 10, (0, 0, 255), -1)
            cv2.putText(
                preview,
                f"REC {elapsed:.1f}s",
                (45, 38),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 0, 255),
                2,
            )
        else:
            cv2.putText(
                preview,
                "Press R to record",
                (20, 38),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 255, 0),
                2,
            )

        cv2.imshow("D435i Recorder", preview)

        key = cv2.waitKey(1) & 0xFF

        if key == ord("r"):
            if writer is None:
                timestamp = datetime.now().strftime(
                    "%Y%m%d_%H%M%S_%f"
                )
                output_path = SAVE_DIR / f"video_{timestamp}.mp4"

                fourcc = cv2.VideoWriter_fourcc(*"mp4v")
                writer = cv2.VideoWriter(
                    str(output_path),
                    fourcc,
                    FPS,
                    (WIDTH, HEIGHT),
                )

                if not writer.isOpened():
                    writer.release()
                    writer = None
                    raise RuntimeError("无法创建 MP4 文件")

                record_start = time.monotonic()
                frame_count = 0
                print(f"\n开始录像: {output_path}")

            else:
                stop_recording()

        elif key == ord("q"):
            break

except KeyboardInterrupt:
    print("\n用户中断程序")

finally:
    stop_recording()
    if started:
        pipeline.stop()
    cv2.destroyAllWindows()
