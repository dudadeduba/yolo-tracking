import argparse
from pathlib import Path
from time import perf_counter

import cv2
import torch
from ultralytics import YOLO


def main():
    parser = argparse.ArgumentParser(description="用电脑摄像头演示 YOLOv8n + ByteTrack，按 Q 或 Esc 退出。")
    parser.add_argument("--camera", type=int, default=0, help="V4L2 摄像头编号，默认 0")
    parser.add_argument(
        "--model", type=Path, default=Path(__file__).resolve().parents[1] / "yolov8n.pt", help="检测模型权重"
    )
    parser.add_argument("--headless", action="store_true", help="关闭预览窗口")
    parser.add_argument("--seconds", type=float, help="预热后的运行秒数，默认持续运行")
    args = parser.parse_args()
    if args.seconds is not None and not 0 < args.seconds < float("inf"):
        parser.error("--seconds 必须是大于 0 的有限数")
    if not args.model.is_file():
        parser.error(f"找不到权重 {args.model}")

    model = YOLO(args.model)
    device = 0 if torch.cuda.is_available() else "cpu"
    camera = cv2.VideoCapture(args.camera, cv2.CAP_V4L2)
    if not camera.isOpened():
        raise SystemExit(f"无法打开 /dev/video{args.camera}，请检查设备权限或是否被其他程序占用。")

    def read_and_track():
        ok, frame = camera.read()
        if not ok or frame is None:
            raise SystemExit("摄像头读取失败。")
        return model.track(
            frame, tracker="bytetrack.yaml", persist=True, imgsz=640, device=device, verbose=False, save=False
        )[0]

    frames = tracked_frames = longest_streak = 0
    streaks = {}
    started = None
    window = "YOLOv8n + ByteTrack"
    try:
        camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        camera.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        camera.set(cv2.CAP_PROP_FPS, 30)
        camera.set(cv2.CAP_PROP_BUFFERSIZE, 2)
        width = int(camera.get(cv2.CAP_PROP_FRAME_WIDTH))
        height = int(camera.get(cv2.CAP_PROP_FRAME_HEIGHT))
        camera_fps = camera.get(cv2.CAP_PROP_FPS)
        processor = torch.cuda.get_device_name(0) if device == 0 else "CPU"
        print(f"/dev/video{args.camera}  {width}×{height} @ {camera_fps:g} FPS  |  {processor}", flush=True)

        for _ in range(15):
            read_and_track()
        started = perf_counter()
        while args.seconds is None or perf_counter() - started < args.seconds:
            result = read_and_track()
            frames += 1
            ids = result.boxes.id
            active_ids = [] if ids is None else ids.int().cpu().tolist()
            streaks = {track_id: streaks.get(track_id, 0) + 1 for track_id in active_ids}
            if streaks:
                tracked_frames += 1
                longest_streak = max(longest_streak, max(streaks.values()))

            if not args.headless:
                canvas = result.plot()
                rate = frames / (perf_counter() - started)
                cv2.putText(
                    canvas, f"{rate:.1f} Hz", (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2
                )
                cv2.imshow(window, canvas)
                key = cv2.waitKey(1) & 0xFF
                if key in (27, ord("q"), ord("Q")) or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                    break
    except KeyboardInterrupt:
        pass
    finally:
        elapsed = perf_counter() - started if started is not None else 0.0
        camera.release()
        if not args.headless:
            cv2.destroyAllWindows()
        if frames:
            print(
                f"{elapsed:.2f} 秒处理 {frames} 帧，平均 {frames / elapsed:.2f} Hz。"
                f"其中 {tracked_frames} 帧有跟踪 ID，同一 ID 最长连续 {longest_streak} 帧。"
            )


if __name__ == "__main__":
    main()
