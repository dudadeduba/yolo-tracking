"""Serial RGB-D detection benchmark. One visible meter, no identity or flight control."""
import time
from collections import Counter

import numpy as np

from bench import ROOT, prepare, decode, init_bundled_runtime
from depth_estimator import DepthEstimator


def measure_one(boxes, estimator, depth, scale, now):
    if len(boxes) != 1:
        estimator.reset()
        return ('MULTIPLE' if boxes else 'NO_TARGET'), None
    _, (x, y, w, h) = boxes[0]
    m = estimator.update(depth, (x, y, x+w, y+h), scale, now)
    if not m:
        return estimator.last_reason, None
    if m.consecutive < estimator.cfg.warmup_frames:
        return 'WARMUP', None
    return 'OK', m.filtered_m


def benchmark(pipe, align, model, scale, seconds=30):
    clock = time.monotonic
    estimator = DepthEstimator()
    times, states = [], Counter()
    last = (-1, -1)
    print('D435i 640x480 @30 RGB-D. Warming up...', flush=True)
    start = report = clock()
    warmup = 10
    while warmup or clock()-start < seconds:
        wait = clock()
        raw = pipe.wait_for_frames(4000)
        received = clock()
        pair = align.process(raw)
        color, depth = pair.get_color_frame(), pair.get_depth_frame()
        if received-start > 12 and warmup:
            raise RuntimeError('No stable RGB-D stream during warmup')
        if not color or not depth:
            continue
        ids = color.get_frame_number(), depth.get_frame_number()
        if any(i <= j for i, j in zip(ids,last)):
            continue
        last = ids
        aligned = clock()
        image, transform = prepare(np.asanyarray(color.get_data()))
        prepared = clock()
        outputs = model.inference(inputs=[image],data_format=['nhwc'])
        inferred = clock()
        boxes = decode(outputs, transform)
        decoded = clock()
        reason, z = measure_one(boxes, estimator, np.asanyarray(depth.get_data()), scale, received)
        end = clock()
        if warmup:
            warmup -= 1
            if warmup == 0:
                estimator.reset()
                start = report = end
            continue
        states[reason] += 1
        times.append([received-wait, aligned-received, prepared-aligned, inferred-prepared,
                      decoded-inferred, end-decoded, end-received, bool(boxes)])
        if end-report >= 1:
            report = end
            distance = f'{z:.2f}m' if z is not None else '-'
            print(f'{end-start:4.1f}s  RGB-D {len(times)/(end-start):.1f} FPS  '
                  f'boxes={len(boxes)}  {reason}  Z={distance}', flush=True)
    elapsed = clock()-start
    if not times:
        raise RuntimeError('No fresh RGB-D pairs')
    data = np.array(times)
    print(f'Fresh pairs/s {len(times)/elapsed:.2f}, detections/s {data[:,7].sum()/elapsed:.2f}, '
          f'valid depth/s {states["OK"]/elapsed:.2f}  ({elapsed:.2f}s)')
    print('Frame counts:',dict(states))
    print('ms: wait, align, prepare, NPU, decode, depth, receipt-to-result')
    print('average', np.round(data[:,:7].mean(axis=0)*1000,2))
    print('p95', np.round(np.percentile(data[:,:7],95,axis=0)*1000,2))


def main():
    import pyrealsense2 as rs
    from rknnlite.api import RKNNLite
    ctx = rs.context()
    import subprocess
    if subprocess.run(['pgrep','-x','realsense2_came'],stdout=subprocess.DEVNULL).returncode == 0:
        raise RuntimeError('RealSense ROS node running. Use --probe to inspect shared topics.')
    for attempt in range(3):
        devices = list(ctx.query_devices())
        if devices:
            break
        time.sleep(1)
    if not devices:
        raise RuntimeError('Python SDK enumerated zero devices. Check --probe for USB access and ROS camera use.')
    matches = []
    for d in devices:
        name = d.get_info(rs.camera_info.name)
        product = d.get_info(rs.camera_info.product_id).lower()
        print('SDK camera:', name, product, flush=True)
        if product == '0b3a' or 'D435I' in name.upper():
            matches.append(d)
    if len(matches) != 1:
        raise RuntimeError(f'Expected one D435i, matched {len(matches)}')
    device = matches[0]
    print('D435i USB', device.get_info(rs.camera_info.usb_type_descriptor))
    cfg = rs.config()
    cfg.enable_device(device.get_info(rs.camera_info.serial_number))
    cfg.enable_stream(rs.stream.color, 640,480,rs.format.bgr8,30)
    cfg.enable_stream(rs.stream.depth, 640,480,rs.format.z16,30)
    pipe = rs.pipeline(ctx)
    model = RKNNLite()
    try:
        if model.load_rknn(str(ROOT/'meter.rknn')) or init_bundled_runtime(model):
            raise RuntimeError('RKNN initialization failed')
        profile = pipe.start(cfg)
        try:
            scale = profile.get_device().first_depth_sensor().get_depth_scale()
            benchmark(pipe, rs.align(rs.stream.color), model, scale)
        finally:
            pipe.stop()
    finally:
        model.release()


if __name__ == '__main__':
    main()
