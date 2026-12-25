"""Ground diagnostics only. Does not start an Agent, request a mode, or publish."""
from collections import Counter
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from px4_link import VehicleLocalPosition,VehicleLandDetected,VehicleStatus,FailsafeFlags


def inspect(node,seconds=10):
    topics={'vehicle_status_v1':VehicleStatus,'vehicle_local_position_v1':VehicleLocalPosition,
            'vehicle_land_detected':VehicleLandDetected,'failsafe_flags':FailsafeFlags}
    last={}
    counts=Counter()
    errors=set()
    def receive(k,m):
        if k=='vehicle_status_v1':
            if m.arming_state!=m.ARMING_STATE_DISARMED or m.nav_state==m.NAVIGATION_STATE_OFFBOARD:
                errors.add('Not disarmed or already in Offboard')
        if k=='failsafe_flags' and m.manual_control_signal_lost:
            errors.add('Manual input missing')
        if k=='vehicle_land_detected' and not m.landed:
            errors.add('Not landed')
        if k in last and m.timestamp<=last[k][1].timestamp:
            return
        last[k]=time.monotonic(),m
        counts[k]+=1
    for k,typ in topics.items():
        node.create_subscription(typ,'/fmu/out/'+k,lambda m,name=k:receive(name,m),qos_profile_sensor_data)
    end=time.monotonic()+seconds
    while time.monotonic()<end:
        rclpy.spin_once(node,timeout_sec=.1)
    for k in topics:
        pubs=node.count_publishers('/fmu/out/'+k)
        age=time.monotonic()-last[k][0] if k in last else float('inf')
        print(k,'publishers',pubs,'unique',counts[k],'age_s',round(age,3))
        if pubs!=1 or counts[k]<2 or age>(1.5 if k=='vehicle_land_detected' else .8):
            errors.add('Missing, duplicated or stale '+k)
    if 'vehicle_local_position_v1' in last:
        m=last['vehicle_local_position_v1'][1]
        print('EKF xy_valid, z_valid, heading_good_for_control:',m.xy_valid,m.z_valid,m.heading_good_for_control)
    if errors:
        raise RuntimeError('; '.join(sorted(errors)))
    print('PASS px4 (telemetry only)')


if __name__=='__main__':
    rclpy.init(args=[])
    node=rclpy.create_node('ground_px4_readonly',start_parameter_services=False,enable_rosout=False)
    try:
        inspect(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
