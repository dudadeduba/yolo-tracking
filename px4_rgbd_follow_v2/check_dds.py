"""Desktop-only DDS telemetry overlay. Subscriptions only, no PX4 commands."""
from collections import deque
import math
import threading
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import VehicleAttitude, VehicleLocalPosition, VehicleStatus

import check_multimeter


class Preview:
    columns = 'px4_timestamp_us arrival_delta_ms yaw_rad north_m_s east_m_s xy_valid v_xy_valid armed'.split()

    def __init__(self, node):
        self.history = deque(maxlen=150)
        self.lock = threading.Lock()
        self.local = self.status = None
        for topic, msg, cb in [
            ('vehicle_attitude', VehicleAttitude, self.attitude),
            ('vehicle_local_position_v1', VehicleLocalPosition, self.position),
            ('vehicle_status_v1', VehicleStatus, self.state)
        ]:
            node.create_subscription(msg, '/fmu/out/'+topic, cb, qos_profile_sensor_data)

    def position(self, m):
        self.local = (time.monotonic(), m.xy_valid, m.v_xy_valid)

    def state(self, m):
        self.status = (time.monotonic(), m.arming_state == m.ARMING_STATE_ARMED)

    def attitude(self, m):
        t = time.monotonic()
        w, x, y, z = map(float, m.q)
        if not .98 < w*w+x*x+y*y+z*z < 1.02:
            return
        yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
        with self.lock:
            if not self.history or m.timestamp > self.history[-1][1]:
                self.history.append((t, m.timestamp, yaw))

    def annotate(self, cv, image, row, now):
        # Match host arrival times only. No assumption of synchronized sensor clocks.
        with self.lock:
            pair = min(self.history, key=lambda item: abs(item[0]-row[0]), default=None)
        local, status = self.local, self.status
        xy, vel = local[1:] if local and now-local[0] < .3 else (None, None)
        armed = status[1] if status and now-status[0] < 2 else None
        values = [None]*5
        line = 'DDS: waiting for fresh attitude and image'
        if pair and abs(pair[0]-row[0]) <= .05 and row[1] <= .3:
            t, stamp, yaw = pair
            delta = (t-row[0])*1000
            f, r = row[14:16]
            # Horizontal heading rotation only. No roll/pitch or mounting compensation.
            n = f*math.cos(yaw)-r*math.sin(yaw)
            e = f*math.sin(yaw)+r*math.cos(yaw)
            values = [stamp, delta, yaw, n, e]
            line = (f'DDS yaw {math.degrees(yaw):+.1f} deg  dt {delta:+.1f} ms  '
                    f'N {n:+.2f} E {e:+.2f} m/s')
        image = cv.copyMakeBorder(image, 0, 58, 0, 0, cv.BORDER_CONSTANT)
        info = f'PREVIEW ONLY   XY {xy}   Vxy {vel}   Armed {armed}'
        for i, text in enumerate((line, info)):
            cv.putText(image, text, (10, image.shape[0]-34+25*i),
                       cv.FONT_HERSHEY_SIMPLEX, .55, (80, 220, 255), 1, cv.LINE_AA)
        return image, row + values + [xy, vel, armed]


if __name__ == '__main__':
    rclpy.init(args=[])
    node = rclpy.create_node('multimeter_dds_preview')
    preview = Preview(node)
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    worker = threading.Thread(target=executor.spin, daemon=True)
    worker.start()
    try:
        check_multimeter.main(preview)
    finally:
        executor.shutdown()
        worker.join(timeout=2)
        node.destroy_node()
        rclpy.try_shutdown()
