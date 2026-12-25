#!/usr/bin/env python3
"""D435i + YOLO/RKNN + conservative PX4 body-velocity follower.

Modes:
  simulate : dependency-free mock measurements; no drone/camera required.
  vision   : camera + model; print computed commands, NEVER send to PX4.
  offboard : explicit opt-in; already-airborne PX4 required; no auto arm/takeoff.

Requires independent RC/manual override, valid PX4 local position/velocity
and a protected test area before *any* powered flight. Not an avoidance system.
"""
import argparse
import asyncio
from dataclasses import dataclass
import math
import threading
import time
from typing import Optional

from follow_core import Observation, Follower, Settings, Command
from depth_estimator import DepthConfig
from target_tracker import TargetTracker, detect


@dataclass
class CameraSample:
    rgb: object
    depth: object
    capture_time: float


class Shared:
    def __init__(self):
        self.lock = threading.Lock()
        self.sample: Optional[CameraSample] = None
        self.sample_seq = 0
        self.observation: Optional[Observation] = None
        self.last_inference_time = 0.0
        self.error = None
        self.depth_info = "NOT_STARTED"
        self.preview = None

    def push_frame(self, sample):
        with self.lock:
            self.sample = sample
            self.sample_seq += 1

    def latest_frame(self, last_seq):
        with self.lock:
            if self.sample_seq == last_seq:
                return last_seq, None
            return self.sample_seq, self.sample

    def read_preview(self):
        with self.lock:
            return self.preview, self.error

    def push_observation(self, sample, detections, estimate):
        with self.lock:
            self.preview = sample, detections, estimate
            self.observation = estimate.observation
            self.depth_info = f"id={estimate.locked_id} {estimate.reason}"
            if estimate.depth:
                self.depth_info += (f" Z={estimate.depth.filtered_m:.2f}m"
                                    f" support={estimate.depth.support}/9")
            self.last_inference_time = time.monotonic()

    def read_status(self):
        with self.lock:
            return self.observation, self.last_inference_time, self.error, self.depth_info

    def fail(self, exc):
        with self.lock:
            self.error = str(exc)


class Vision:
    def __init__(self, args):
        self.args = args
        self.shared = Shared()
        self.stop_event = threading.Event()
        self.reselect = threading.Event()
        self.cam_thread = threading.Thread(target=self._capture, daemon=True)
        self.infer_thread = threading.Thread(target=self._inference, daemon=True)
        self.intrinsics = None
        self.depth_scale = None
        self.camera_ready = threading.Event()

    def start(self):
        self.cam_thread.start()
        self.infer_thread.start()

    def stop(self):
        self.stop_event.set()
        self.cam_thread.join(timeout=3)
        self.infer_thread.join(timeout=3)

    def _capture(self):
        try:
            import numpy as np
            import pyrealsense2 as rs
            pipeline = rs.pipeline()
            cfg = rs.config()
            if getattr(self.args, "serial", None):
                cfg.enable_device(self.args.serial)
            cfg.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
            cfg.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
            pipe_started = False
            try:
                profile = pipeline.start(cfg)
                pipe_started = True
                self.depth_scale = profile.get_device().first_depth_sensor().get_depth_scale()
                cprof = profile.get_stream(rs.stream.color).as_video_stream_profile()
                self.intrinsics = cprof.get_intrinsics()
                align = rs.align(rs.stream.color)
                self.camera_ready.set()
                last_pair = (-1, -1)
                while not self.stop_event.is_set():
                    raw = pipeline.wait_for_frames(timeout_ms=2500)
                    captured = time.monotonic()
                    aligned = align.process(raw)
                    rgb = aligned.get_color_frame()
                    depth = aligned.get_depth_frame()
                    if not rgb or not depth:
                        continue
                    pair = rgb.get_frame_number(), depth.get_frame_number()
                    if any(a <= b for a, b in zip(pair, last_pair)):
                        continue
                    last_pair = pair
                    # Own copies: RealSense buffers are recycled by the driver.
                    img = np.asanyarray(rgb.get_data()).copy()
                    dep = np.asanyarray(depth.get_data()).copy()
                    self.shared.push_frame(CameraSample(img, dep, captured))
            finally:
                if pipe_started:
                    pipeline.stop()
        except Exception as exc:
            self.shared.fail(f"Camera: {exc}")
            self.camera_ready.set()
            self.stop_event.set()

    def _inference(self):
        try:
            from ultralytics import YOLO
            model = YOLO(self.args.model)
            if not self.camera_ready.wait(timeout=12.0):
                raise RuntimeError("Camera did not initialize")
            if self.stop_event.is_set():
                return
            last_seq = 0
            tracker = TargetTracker(DepthConfig(
                max_m=self.args.max_depth,
                max_jump_m=self.args.depth_max_jump,
                alpha=self.args.depth_alpha,
                warmup_frames=self.args.warmup_frames,
            ), self.args.camera_down_deg)
            desktop = getattr(self.args, "desktop_meter", False)
            if desktop:
                from pc_meter import DesktopMeter
                tracker = DesktopMeter(tracker.estimator.cfg, self.args.camera_down_deg, self.args.conf)
            print("[vision] camera/model ready", flush=True)
            while not self.stop_event.is_set():
                seq, sample = self.shared.latest_frame(last_seq)
                if sample is None:
                    time.sleep(0.007)
                    continue
                last_seq = seq
                if self.reselect.is_set():
                    tracker.reset()
                    self.reselect.clear()
                if desktop:
                    raw = tracker.detect(model, sample.rgb, self.args.target_class)
                    detections, estimate = tracker.update(raw, sample.depth, self.depth_scale,
                                                          self.intrinsics, sample.capture_time)
                else:
                    detections = detect(model, sample.rgb, self.args.target_class, self.args.conf)
                    estimate = tracker.update(detections, sample.depth, self.depth_scale,
                                              self.intrinsics, sample.capture_time)
                self.shared.push_observation(sample, detections, estimate)
        except Exception as exc:
            self.shared.fail(f"Inference: {exc}")
            self.stop_event.set()


def report(cmd: Command, obs: Optional[Observation], error=None):
    if error:
        print(f"ERROR: {error}")
    if obs:
        print(f"{cmd.status:>15s} d={obs.forward_m:.2f}m "
              f"bearing={math.degrees(obs.bearing_rad):+.1f}deg "
              f"-> forward={cmd.forward_m_s:+.2f}m/s "
              f"yaw={cmd.yaw_rate_deg_s:+.1f}deg/s")
    else:
        print(f"{cmd.status:>15s} -> forward=0 yaw=0")


async def mode_simulate(follower, args):
    print("No camera, PX4 or MAVSDK. Commands only.")
    t0 = time.monotonic()
    while time.monotonic()-t0 < args.duration:
        now = time.monotonic()
        dt = now-t0
        # Target starts far on the right, then approaches; occasional dropout.
        obs = None if 7.0 < dt < 7.6 else Observation(
            now, math.radians(12.0*math.cos(dt/4)),
            3.4-0.06*dt, 0.95)
        report(follower.command(obs, now), obs)
        await asyncio.sleep(0.5)


async def mode_vision(follower, vision, args):
    print("VISION ONLY: no PX4 connection or flight commands.")
    deadline = time.monotonic() + args.duration
    while time.monotonic() < deadline and not vision.stop_event.is_set():
        obs, last_inference, error, depth_info = vision.shared.read_status()
        now = time.monotonic()
        if now-last_inference > 0.7:
            obs = None
        cmd = follower.command(obs, now)
        report(cmd, obs, error)
        print(f"   {depth_info}")
        await asyncio.sleep(0.5)
    error = vision.shared.read_status()[2]
    if error:
        raise RuntimeError(error)


async def run_offboard(follower, vision, args):
    if not args.enable_flight:
        raise RuntimeError("Use --enable-flight only after SITL and no-props checks")
    from mavsdk_grpc import System
    from mavsdk_grpc.offboard import VelocityBodyYawspeed, OffboardError
    from mavsdk_grpc.telemetry import FlightMode

    # Exact MAVLink endpoint is board-specific (serial or UDP).
    drone = System()
    print(f"[PX4] Connecting: {args.mavlink}")
    await drone.connect(system_address=args.mavlink)
    async def first_with_timeout(stream, seconds=10):
        return await asyncio.wait_for(anext(stream), seconds)

    # Wait for connection, no automatic arming or takeoff.
    async def await_connection():
        async for state in drone.core.connection_state():
            if state.is_connected:
                return
    await asyncio.wait_for(await_connection(), timeout=15)
    print("[PX4] Connected")

    health = await first_with_timeout(drone.telemetry.health())
    airborne = await first_with_timeout(drone.telemetry.in_air())
    flight_mode = await first_with_timeout(drone.telemetry.flight_mode())
    print(f"[PX4] local_position_ok={health.is_local_position_ok}, "
          f"in_air={airborne}, mode={flight_mode}")
    if not airborne:
        raise RuntimeError("Vehicle is not airborne: manually take off and hover first")
    # Conservative prerequisite for return-to-HOLD to work; a velocity-only
    # estimator may need different integration and safety strategy.
    if not health.is_local_position_ok:
        raise RuntimeError("No valid local position: verify optical-flow/ToF EKF in QGC")
    if flight_mode not in (FlightMode.POSCTL, FlightMode.HOLD):
        raise RuntimeError("Start only from manual stabilized position/hold mode")

    deadline = time.monotonic()+10.0
    print("[PX4] Checking fresh camera detections...")
    ready = False
    while time.monotonic() < deadline:
        obs, t_inf, err, _ = vision.shared.read_status()
        if err:
            raise RuntimeError(err)
        if follower.command(obs, time.monotonic()).status == "TRACKING":
            ready = True
            break
        await asyncio.sleep(0.15)
    if not ready:
        raise RuntimeError("No fresh target/depth; Offboard not started")

    zero = VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0)
    offboard_started = False
    # Live status checks must not be tied to the YOLO inference thread.
    px4_state = {"flight_mode": flight_mode, "health_ok": True}
    async def monitor_modes():
        async for mode in drone.telemetry.flight_mode():
            px4_state["flight_mode"] = mode

    async def monitor_health():
        async for h in drone.telemetry.health():
            px4_state["health_ok"] = h.is_local_position_ok

    monitors = [asyncio.create_task(monitor_modes()),
                asyncio.create_task(monitor_health())]
    try:
        # Setpoint before entering Offboard. MAVSDK resends at 20 Hz.
        await drone.offboard.set_velocity_body(zero)
        await asyncio.sleep(1.2)
        await drone.offboard.start()
        offboard_started = True
        print("[PX4] OFFBOARD ACTIVE; RC/manual takeover must remain available")
        end_time = time.monotonic() + args.duration
        last_print = 0
        mode_grace_until = time.monotonic() + 1.0
        while time.monotonic() < end_time:
            now = time.monotonic()
            if not px4_state["health_ok"]:
                raise RuntimeError("PX4 local position lost: request exit from Offboard")
            # If the pilot takes over, DO NOT attempt to re-enter Offboard.
            if now > mode_grace_until and px4_state["flight_mode"] != FlightMode.OFFBOARD:
                raise RuntimeError(f"PX4 changed mode: {px4_state['flight_mode']}")
            obs, t_inf, err, _ = vision.shared.read_status()
            if err:
                raise RuntimeError(err)
            if now - t_inf > 0.7:
                obs = None
            cmd = follower.command(obs, now)
            await drone.offboard.set_velocity_body(
                VelocityBodyYawspeed(cmd.forward_m_s, cmd.right_m_s,
                                     cmd.down_m_s, cmd.yaw_rate_deg_s))
            if now-last_print > 0.5:
                report(cmd, obs)
                last_print = now
            # Control can react independently of slower neural inference.
            await asyncio.sleep(0.10)
    finally:
        for task in monitors:
            task.cancel()
        await asyncio.gather(*monitors, return_exceptions=True)
        if offboard_started:
            try:
                await drone.offboard.set_velocity_body(zero)
                await asyncio.sleep(0.35)
                await drone.offboard.stop()  # PX4 usually transitions to HOLD
                print("[PX4] Offboard stopped; verify actual mode in QGC")
            except Exception as exc:
                print(f"[PX4] Could not confirm HOLD: {exc}. Take over with RC!")


async def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=["simulate", "vision", "offboard"],
                        default="simulate")
    parser.add_argument("--model", default="best_rknn_model",
                        help="Ultralytics RKNN model directory on RK3588S2")
    parser.add_argument("--target-class", type=int, default=0,
                        help="Class index from best.pt/data.yaml")
    parser.add_argument("--conf", type=float, default=0.35)
    parser.add_argument("--max-depth", type=float, default=5.0)
    parser.add_argument("--depth-max-jump", type=float, default=0.35,
                        help="Reject jumps bigger than this many metres")
    parser.add_argument("--depth-alpha", type=float, default=0.30,
                        help="Depth EMA new-measurement weight (0..1)")
    parser.add_argument("--warmup-frames", type=int, default=3,
                        help="Consecutive trustworthy depth frames before following")
    parser.add_argument("--camera-down-deg", type=float, default=0.0,
                        help="Fixed downward pitch from body forward, degrees")
    parser.add_argument("--target-distance", type=float, default=2.2)
    parser.add_argument("--duration", type=float, default=30.0)
    parser.add_argument("--mavlink", default="udpin://0.0.0.0:14540")
    parser.add_argument("--enable-flight", action="store_true")
    args = parser.parse_args()
    if not 0 < args.conf <= 1 or not 0.35 < args.max_depth < math.inf:
        parser.error("Invalid confidence or depth range")
    if not -90 <= args.camera_down_deg <= 90 or not math.isfinite(args.depth_max_jump):
        parser.error("Invalid camera tilt or depth jump")
    if not 0 < args.depth_alpha <= 1:
        parser.error("--depth-alpha must be in (0,1]")
    if args.warmup_frames < 1 or args.depth_max_jump <= 0:
        parser.error("--warmup-frames must be >=1 and --depth-max-jump >0")

    follower = Follower(Settings(target_m=args.target_distance))
    if args.mode == "simulate":
        await mode_simulate(follower, args)
        return

    vision = Vision(args)
    vision.start()
    try:
        if args.mode == "vision":
            await mode_vision(follower, vision, args)
        else:
            await run_offboard(follower, vision, args)
    finally:
        vision.stop()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("Stopped by user")
