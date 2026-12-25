"""D435i multimeter bench test. No MAVSDK, PX4 connection or command transmission."""
import argparse
import csv
import math
from pathlib import Path
import time

from follow_core import Follower, Settings
from follow_demo import Vision

MODEL = (Path(__file__).resolve().parents[1] /
         "runs/detect/multimeter2_yolov8n_aug/weights/best.pt")
WINDOW = "D435i | PREVIEW ONLY | R reselect, Q quit"


def render(cv2, packet, follower, now):
    sample, detections, est = packet
    image = sample.rgb.copy()
    age = now - sample.capture_time
    cmd = follower.command(est.observation, now)
    for d in detections:
        x, y, x2, y2 = map(round, d.box)
        color = (50, 240, 90) if d is est.target else (0, 175, 255)
        cv2.rectangle(image, (x, y), (x2, y2), color, 2)
        cv2.putText(image, f"multimeter #{d.track_id} {d.confidence:.2f}",
                    (x, max(18, y-5)), cv2.FONT_HERSHEY_SIMPLEX, .48, color, 1, cv2.LINE_AA)
    m = est.depth
    f, r, down = est.frd or (None, None, None)
    obs = est.observation
    bearing = math.degrees(obs.bearing_rad) if obs else None
    status = "STALE" if age > follower.cfg.max_advance_age_s else cmd.status
    lines = [f"Lock #{est.locked_id}  {est.reason}  age {age*1000:.0f} ms",
             f"Z raw {m.raw_m:.2f} filtered {m.filtered_m:.2f} m  support {m.support}/9"
             if m else "Z unavailable",
             f"Forward {f:.2f}  Right {r:+.2f}  Down {down:+.2f} m"
             if est.frd else "Position unavailable",
             f"{status}  vx {cmd.forward_m_s:+.2f} m/s  yaw {cmd.yaw_rate_deg_s:+.1f} deg/s"]
    # Place text below the image so it never hides a detection.
    image = cv2.copyMakeBorder(image, 0, 110, 0, 0, cv2.BORDER_CONSTANT)
    for i, line in enumerate(lines):
        cv2.putText(image, line, (10, sample.rgb.shape[0]+23+25*i),
                    cv2.FONT_HERSHEY_SIMPLEX, .59, (245, 245, 245), 1, cv2.LINE_AA)
    row = [sample.capture_time, age, est.locked_id, est.reason,
           est.target.confidence if est.target else None,
           m.raw_m if m else None, m.filtered_m if m else None, m.support if m else None,
           f, r, down, obs.forward_m if obs else None, bearing, status,
           cmd.forward_m_s, cmd.right_m_s, cmd.down_m_s, cmd.yaw_rate_deg_s]
    return image, row


def main(telemetry=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=MODEL)
    parser.add_argument("--camera-down-deg", type=float, default=0)
    parser.add_argument("--target-distance", type=float, default=2.2)
    parser.add_argument("--conf", type=float, default=.35)
    parser.add_argument("--csv", type=Path, help="Optional new CSV file (will not overwrite)")
    parser.set_defaults(desktop_meter=True, target_class=0, max_depth=5., depth_max_jump=.35,
                        depth_alpha=.30, warmup_frames=3)
    args = parser.parse_args()
    if not args.model.is_file():
        parser.error(f"Missing model {args.model}")
    if not 0 < args.conf <= 1 or not -90 <= args.camera_down_deg <= 90:
        parser.error("Invalid confidence or camera tilt")
    follower = Follower(Settings(target_m=args.target_distance))
    import cv2
    import pyrealsense2 as rs
    ctx = rs.context()
    args.serial = next((d.get_info(rs.camera_info.serial_number) for d in ctx.query_devices()
                        if "D435I" in d.get_info(rs.camera_info.name).upper()), None)
    if args.serial is None:
        parser.error("D435i unavailable. Check USB connection and permissions.")
    vision = Vision(args)
    log = args.csv.open("x", newline="") if args.csv else None
    try:
        if log:
            writer = csv.writer(log)
            writer.writerow("capture_s age_s lock_id reason confidence raw_z_m filtered_z_m support "
                            "forward_m right_m down_m control_distance_m bearing_deg status "
                            "vx_m_s vy_m_s vz_m_s yaw_deg_s".split() +
                            (telemetry.columns if telemetry else []))
        cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
        vision.start()
        previous = None
        start = time.monotonic()
        last_result = start
        while True:
            packet, error = vision.shared.read_preview()
            if error:
                raise RuntimeError(error)
            now = time.monotonic()
            if packet:
                image, row = render(cv2, packet, follower, now)
                if telemetry:
                    image, row = telemetry.annotate(cv2, image, row, now)
                cv2.imshow(WINDOW, image)
                if packet is not previous:
                    last_result = now
                    if log:
                        writer.writerow(row)
                previous = packet
                # Initial model warmup can take seconds. Stale frames still
                # produce zero commands, but only a stalled worker ends preview.
                if now - last_result > 3:
                    raise RuntimeError("No fresh inference for 3 s")
            elif now - start > 30:
                raise RuntimeError("No camera/model output for 30 s")
            key = cv2.waitKey(10) & 255
            if key in (27, ord("q"), ord("Q")) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                break
            if key in (ord("r"), ord("R")):
                vision.reselect.set()
    finally:
        if vision.cam_thread.ident is not None:
            vision.stop()
        cv2.destroyAllWindows()
        if log:
            log.close()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
