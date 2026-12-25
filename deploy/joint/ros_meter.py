"""Time-matched ROS RGB-D + RKNN throughput and VINS stream monitoring. No flight I/O."""
import csv
import os
import json
import base64
from collections import Counter, deque
from threading import Condition, Thread, Event
from time import monotonic, sleep

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters, ListParameters, SetParameters
from rclpy.parameter import Parameter, parameter_value_to_python
from sensor_msgs.msg import Image, Imu, CameraInfo

from bench import ROOT, prepare, decode, init_bundled_runtime
from live import measure_one
from depth_estimator import DepthEstimator

PREFIX = '/camera/camera/'
TOPICS = {
    'rgb': (Image, PREFIX+'color/image_raw'),
    'depth': (Image, PREFIX+'aligned_depth_to_color/image_raw'),
    'left': (Image, PREFIX+'infra1/image_rect_raw'),
    'right': (Image, PREFIX+'infra2/image_rect_raw'),
    'imu': (Imu, PREFIX+'imu'),
    'info': (CameraInfo, PREFIX+'color/camera_info'),
    'odom': (Odometry, '/odometry'),
    'pose': (Odometry, '/camera_pose'),
}
REQUIRED = ('rgb','depth','left','right','imu','info','pairs')


def image_array(msg, depth=False):
    h,w = msg.height,msg.width
    fmt = msg.encoding.lower()
    if (w,h) != (640,480):
        raise ValueError(f'Expected 640x480, received {w}x{h}')
    if depth:
        if fmt != '16uc1':
            raise ValueError(f'Expected aligned 16UC1 millimetres, got {fmt}')
        data = np.ndarray((h,w), dtype='>u2' if msg.is_bigendian else '<u2',
                          buffer=msg.data, strides=(msg.step,2))
        return data.astype(np.uint16, copy=False)
    if fmt not in ('rgb8','bgr8'):
        raise ValueError(f'Unsupported color format {fmt}')
    data = np.ndarray((h,w,3), np.uint8, buffer=msg.data, strides=(msg.step,3,1))
    return cv2.cvtColor(data, cv2.COLOR_RGB2BGR) if fmt == 'rgb8' else data


class Streams:
    """Keep at most one complete pair awaiting inference. Never reuse an image."""
    def __init__(self):
        self.cv = Condition()
        self.pending = {'rgb':deque(maxlen=4),'depth':deque(maxlen=4)}
        self.latest = self.info = self.error = None
        self.count = Counter()
        self.arrivals = Counter()
        self.seen = {}
        self.last = {}
        self.done = False

    def __enter__(self):
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node('host2_joint_meter',start_parameter_services=False,
                                       enable_rosout=False)
        for key,(kind,topic) in TOPICS.items():
            self.node.create_subscription(kind,topic,lambda msg,k=key:self.receive(k,msg),
                                          qos_profile_sensor_data)
        self.thread = Thread(target=self.spin,daemon=True)
        self.thread.start()
        return self

    def __exit__(self,*args):
        self.done = True
        self.thread.join()
        self.node.destroy_node()
        rclpy.shutdown()

    def spin(self):
        try:
            while not self.done:
                rclpy.spin_once(self.node,timeout_sec=.1)
        except Exception as exc:
            with self.cv:
                self.error = exc
                self.cv.notify_all()

    def receive(self,key,msg):
        now = monotonic()
        stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        with self.cv:
            self.arrivals[key] += 1
            if stamp <= self.seen.get(key,0):
                return
            self.seen[key] = stamp
            self.last[key] = now
            self.count[key] += 1
            if key == 'info':
                self.info = msg
            if key not in self.pending:
                return
            self.pending[key].append((stamp, now, msg))
            rgb,depth = self.pending.values()
            while rgb and depth:
                delta = rgb[0][0]-depth[0][0]
                # 15 ms is less than half a frame at 30 Hz.
                if abs(delta) > 15_000_000:
                    (rgb if delta<0 else depth).popleft()
                    self.count['skew_drop'] += 1
                    continue
                if self.latest is not None:
                    self.count['replaced'] += 1
                self.latest = (rgb.popleft(), depth.popleft())
                self.last['pairs'] = now
                self.count['pairs'] += 1
                self.cv.notify_all()

    def camera_call(self, kind, name, request):
        client = self.node.create_client(kind, PREFIX + name)
        try:
            if not client.wait_for_service(timeout_sec=4.0):
                raise RuntimeError('Missing camera parameter service: '+name)
            future = client.call_async(request)
            done = Event()
            future.add_done_callback(lambda _: done.set())
            if not done.wait(4):
                raise RuntimeError('Camera parameter request timed out: '+name)
            return future.result()
        finally:
            self.node.destroy_client(client)

    def diagnose(self, settings):
        with self.cv:
            print('Raw arrivals:', dict(self.arrivals), 'unique:', dict(self.count))
        for topic, types in sorted(self.node.get_topic_names_and_types()):
            if not any(t in ('sensor_msgs/msg/Image', 'sensor_msgs/msg/CameraInfo',
                             'sensor_msgs/msg/Imu') for t in types):
                continue
            publishers = self.node.get_publishers_info_by_topic(topic)
            print(topic, 'publishers:', len(publishers),
                  [(p.node_name, p.qos_profile.reliability.name) for p in publishers])
        available = self.camera_call(ListParameters, 'list_parameters',
                                     ListParameters.Request()).result.names
        names = [name for name in settings if name in available]
        print('Undeclared camera settings:', sorted(set(settings) - set(names)))
        request = GetParameters.Request(names=names)
        response = self.camera_call(GetParameters, 'get_parameters', request)
        for name, value in zip(names, response.values):
            actual = parameter_value_to_python(value)
            print(name, actual, 'requested:', settings[name])

    def confirm_projector_off(self):
        key = 'depth_module.emitter_enabled'
        def read():
            values = self.camera_call(GetParameters, 'get_parameters', GetParameters.Request(names=[key])).values
            if not values or values[0].type != Parameter.Type.INTEGER.value:
                raise RuntimeError('Cannot verify '+key)
            return values[0].integer_value
        if read() != 0:
            off = Parameter(key, value=0).to_parameter_msg()
            results = self.camera_call(SetParameters, 'set_parameters', SetParameters.Request(parameters=[off])).results
            if not results or not results[0].successful or read() != 0:
                raise RuntimeError('Could not apply the course projector setting')
        print('Confirmed depth_module.emitter_enabled=0')

    def wait_ready(self,timeout,check):
        end = monotonic()+timeout
        while True:
            check()
            with self.cv:
                if self.error:
                    raise self.error
                missing = [k for k in REQUIRED if monotonic()-self.last.get(k,-1e10) > 1]
                if not missing and min(self.count[k] for k in REQUIRED)>=3:
                    print('Live ROS streams:',dict(self.count))
                    return
                if monotonic() >= end:
                    raise RuntimeError(f'Missing or unsynchronized streams: {missing}, counts={dict(self.count)}')
                self.cv.wait(.15)

    def get(self,check):
        end = monotonic()+2
        while True:
            check()
            with self.cv:
                if self.error:
                    raise self.error
                if monotonic() > end:
                    raise RuntimeError(f'No fresh RGB-D pair in 2 s: {dict(self.count)}')
                if self.latest is None or self.info is None:
                    self.cv.wait(.1)
                    continue
                rgb,depth = self.latest
                self.latest = None
                if monotonic()-min(rgb[1],depth[1]) < .2:
                    return rgb,depth,self.info

    def snapshot(self):
        with self.cv:
            counts = self.count.copy()
            for key in ('rgb', 'depth'):
                counts['raw_'+key] = self.arrivals[key]
            return counts, self.last.copy()


def stream_baseline(streams, check, seconds=8):
    print('VINS + camera baseline, inference off. Initializing VINS...')
    sleep(2)
    before, _ = streams.snapshot()
    start = monotonic()
    while monotonic() - start < seconds:
        check()
        sleep(.1)
    counts, _ = streams.snapshot()
    elapsed = monotonic() - start
    keys = [*TOPICS, 'raw_rgb', 'raw_depth', 'pairs', 'skew_drop']
    print('Baseline Hz:', {k: round((counts[k]-before[k])/elapsed, 2) for k in keys})
    # The baseline deliberately does not consume pairs. Discard the old one.
    with streams.cv:
        streams.latest = None


def measure(streams, model, check, seconds=30, warmup=10):
    tracking = os.getenv('METER_BYTETRACK') == '1'
    if tracking:
        from meter_tracks import MeterTracks
        tracks = MeterTracks()
        from target_ros import camera_point, PointStamped
        optical = streams.node.create_publisher(PointStamped,'/tracking/target_camera',5)
    estimator = DepthEstimator()
    field = getattr(streams,"field",None)
    continuous = seconds is None
    detected = 0
    states, timings = Counter(), deque(maxlen=300) if continuous else []
    samples = []
    mode = os.getenv('JOINT_SAMPLES')
    sample_times = deque([2, 12, 22] if mode == '1' else [])
    if mode == 'collect':
        sample_times = deque(i / 3 for i in range(min(90, int(seconds * 3))))
        print('Collecting up to 3 RGB frames/s including missed and multiple detections.')
    print('Warming up. Keep the meter visible, and initialize VINS as in the lab.')
    start = monotonic()
    with open('joint.csv','w',newline='') as log:
        writer = csv.writer(log)
        columns = 'rgb_ns depth_ns dt_ms detections confidence state z_m right_m down_m ' \
                        'prepare_ms npu_ms decode_depth_ms arrival_to_result_ms locked_id'
        if field:
            columns += ' elapsed_s live_ids hit injected capture_to_publish_ms'
        writer.writerow(columns.split())
        while warmup or continuous or monotonic()-start < seconds:
            (stamp,rt,color),(ds,dt,depth),info = streams.get(check)
            if (info.width,info.height)!=(color.width,color.height) or min(info.k[0],info.k[4])<=0:
                raise ValueError('Color camera intrinsics are missing or incompatible')
            t0 = monotonic()
            image,transform = prepare(image_array(color))
            z16 = image_array(depth,depth=True)
            t1 = monotonic()
            outputs = model.inference(inputs=[image],data_format=['nhwc'])
            t2 = monotonic()
            key = None
            if tracking:
                boxes = decode(outputs,transform,.10)
                if field:
                    boxes = field.filter_boxes(boxes,t2)
                result = tracks.update(boxes,z16,stamp/1e9,info.k)
                state,key = result.reason,result.locked_id
                score = result.target.confidence if result.target else None
                z,right,down = result.frd if state=='OK' else (None,None,None)
            else:
                boxes = decode(outputs,transform)
                state,z = measure_one(boxes,estimator,z16,.001,rt)
                right = down = score = None
                if len(boxes)==1:
                    score,(x,y,w,h) = boxes[0]
                    if z is not None:
                        right = (x+w/2-info.k[2])*z/info.k[0]
                        down = (y+h/2-info.k[5])*z/info.k[4]
            now = monotonic()
            if warmup:
                warmup -= 1
                if warmup == 0:
                    if tracking:
                        tracks = MeterTracks()
                    estimator.reset()
                    before,_ = streams.snapshot()
                    start = report = now
                    if field:
                        field.start=start
                    print("Continuous tracking" if continuous else f"Starting {seconds}s joint test")
                continue
            if now-min(rt,dt) > .30:
                state,z,right,down = 'STALE',None,None,None
                if tracking and key is not None:
                    tracks.lock.ambiguous = True
                estimator.reset()
            if tracking:
                optical.publish(camera_point(color.header, result, info.k, state=='STALE'))
            if sample_times and now-start >= sample_times[0]:
                while sample_times and sample_times[0] <= now-start:
                    sample_times.popleft()
                samples.append((stamp, color, boxes))
            detected += bool(boxes) and state != "STALE"
            states[state] += 1
            if state == 'MULTIPLE' and states[state] <= 5:
                print('Multiple [score,x,y,w,h]:',
                      [[round(float(score_i), 3), *map(round, rect)] for score_i, rect in boxes[:5]])
            ms = [1e3*(t1-t0),1e3*(t2-t1),1e3*(now-t2),1e3*(now-min(rt,dt))]
            timings.append(ms)
            extra = field.record(now-start,stamp,color,boxes,tracks,result,state) if field else []
            writer.writerow([stamp,ds,(stamp-ds)/1e6,len(boxes),score,state,z,right,down,*ms,key,*extra])
            if now-report >= 1:
                if continuous and log.tell() > 16*1024*1024:
                    log.seek(0)
                    log.truncate()
                    writer.writerow(columns.split())
                report=now
                log.flush()
                counts,_=streams.snapshot()
                print(f'{now-start:4.1f}s processed={sum(states.values())/(now-start):.1f} Hz  '
                      f'odom={counts["odom"]-before["odom"]} pose={counts["pose"]-before["pose"]} '
                      f'boxes={len(boxes)} ID={key} {state} Z={round(z,3) if z else "-"}')
    elapsed = monotonic()-start
    after,last = streams.snapshot()
    rates = {k:round((after[k]-before[k])/elapsed,2) for k in (*TOPICS, 'raw_rgb', 'raw_depth')}
    print('ROS Hz (raw_* before timestamp filtering):',rates)
    print('Pairs, excess skew drops, pending frames replaced:',
          [after[k]-before[k] for k in ('pairs','skew_drop','replaced')])
    print('Frames by state:',dict(states))
    print(f'Processed {len(timings)/elapsed:.2f} Hz, detected '
          f'{detected/elapsed:.2f} Hz, '
          f'valid target depth {states["OK"]/elapsed:.2f} Hz')
    print('ms [prepare, NPU, decode+depth, first ROS receipt to result] avg / p95:',
          np.round(np.mean(timings,axis=0),2), np.round(np.percentile(timings,95,axis=0),2))
    # Encode only after timing ends. Send lossless frames over the existing SSH pipe.
    for stamp, color, boxes in samples:
        ok, data = cv2.imencode('.png', image_array(color))
        if not ok:
            raise RuntimeError('PNG encoding failed')
        print('JOINT_SAMPLE', stamp, json.dumps(boxes, separators=(',', ':')),
              base64.b64encode(data).decode('ascii'))
    if mode == 'collect':
        print('JOINT_COMPLETE', len(samples))
    def recent(key):
        return rates[key]>0 and monotonic()-last.get(key,-1e10)<1
    if not all(recent(k) for k in REQUIRED[:-1]):
        raise RuntimeError('One or more camera/IMU streams stalled')
    if not (field and field.case=='vision') and not any(recent(k) for k in ('odom','pose')):
        raise RuntimeError('No recent VINS output on /odometry or /camera_pose. Check VINS initialization and vins.log.')
    if not states['OK']:
        raise RuntimeError('No valid target depth. Check target, lighting and depth coverage.')


    if field:
        field.finish(rates,{k:after[k]-before[k] for k in ('pairs','skew_drop','replaced')})


def run_test(streams,check):
    from rknnlite.api import RKNNLite
    cv2.setNumThreads(1)
    model = RKNNLite()
    try:
        if model.load_rknn(str(ROOT/'meter.rknn')) or init_bundled_runtime(model):
            raise RuntimeError('RKNN initialization failed')
        seconds=int(os.getenv('METER_SECONDS','30'))
        if not 1<=seconds<=3600:
            raise ValueError("METER_SECONDS must be in [1,3600]")
        if os.getenv('METER_CONTINUOUS')=='1':
            if os.getenv('FIELD_CASE') or os.getenv('JOINT_SAMPLES') or os.getenv('METER_BYTETRACK')!='1':
                raise ValueError('Continuous tracking cannot run a benchmark')
            seconds=None
        measure(streams,model,check,seconds=seconds)
    finally:
        model.release()
