"""Synthetic ROS publishers for the private test namespace only."""
import math
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
from ground_link import (TOPICS, EV, VISION, VehicleStatus, VehicleOdometry,
                         Context, SingleThreadedExecutor, rclpy, sensor, assess, valid_ev)
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool, String


def main(case):
    if os.getpid()!=1 or socket.if_nameindex()!=[(1,'lo')]:
        raise SystemExit('Use test_ground_ros.sh only')
    executors=[]
    nodes=[]
    for domain,local in [(32,'0'),(93,'1')]:
        os.environ['ROS_LOCALHOST_ONLY']=local
        ctx=Context()
        ctx.init(args=[],domain_id=domain,initialize_logging=not nodes)
        node=rclpy.create_node('fixture_'+str(domain),context=ctx)
        nodes.append(node)
        ex=SingleThreadedExecutor(context=ctx)
        ex.add_node(node)
        executors.append(ex)
    px,track=nodes
    topics={k:px.create_publisher(cls,'/fmu/out/'+name,5) for k,(name,cls,age) in TOPICS.items()}
    data={k:cls() for k,(name,cls,age) in TOPICS.items()}
    data['status'].arming_state=1
    data['status'].nav_state=2
    data['status'].pre_flight_checks_pass=True
    data['land'].landed=True
    data['rc'].data_source=1
    data['rc'].valid=True
    data['ekf'].cs_ev_pos=True
    data['battery'].connected=True
    data['battery'].remaining=.8
    for k in ('xy_valid','z_valid','v_xy_valid','v_z_valid','heading_good_for_control'):
        setattr(data['pos'],k,True)
    ev=VehicleOdometry(pose_frame=2,velocity_frame=2,q=[1.,0.,0.,0.],
          position_variance=[.01]*3,orientation_variance=[.01]*3,velocity_variance=[.01]*3)
    od=Odometry()
    od.header.frame_id='vins_world'
    od.child_frame_id='base_link_vins'
    od.pose.pose.orientation.w=1.
    pose=PoseStamped()
    pose.header.frame_id='vins_world'
    source=track.create_publisher(VehicleOdometry,VISION,5)
    body=track.create_publisher(Odometry,'/vins/body_odometry',5)
    ego=track.create_publisher(Odometry,'/ego/odometry',5)
    valid=track.create_publisher(Bool,'/tracking/goal_valid',5)
    state=track.create_publisher(String,'/tracking/state',5)
    reference=track.create_publisher(PoseStamped,'/tracking/reference',5)
    sent=[]
    px.create_subscription(VehicleOdometry,EV,lambda m:sent.append(m.timestamp_sample),sensor)
    real_case={'armed':'ev-preflight','conflict':'ev-preflight'}.get(case,case)
    if case=='armed':
        data['status'].arming_state=2
    if case=='conflict':
        px.create_publisher(VehicleOdometry,EV,5)
    script=Path(__file__).resolve().parent/'host2/ground_link.py'
    with tempfile.TemporaryDirectory() as d:
        proc=subprocess.Popen([sys.executable,'-u',str(script),real_case],cwd=d)
        t0=time.monotonic()
        try:
            while proc.poll() is None:
                elapsed=time.monotonic()-t0
                assert elapsed<55,'timeout'
                now=px.get_clock().now()
                stamp=now.nanoseconds//1000
                if case=='rc':
                    data['status'].nav_state=1 if 7<elapsed<13 else 2
                if case=='ev-check' and sent:
                    t=(stamp-sent[0])/1e6
                    x=.5 if 6<t<27 else 0.
                    y=.5 if 13<t<27 else 0.
                    z=.3 if 20<t<27 else 0.
                    od.pose.pose.position.x=x
                    od.pose.pose.position.y=-y
                    od.pose.pose.position.z=z
                    data['pos'].x=x
                    data['pos'].y=y
                    data['pos'].z=-z
                    ev.position=[-y,x,-z]
                for k,m in data.items():
                    m.timestamp=stamp
                    topics[k].publish(m)
                od.header.stamp=now.to_msg()
                body.publish(od)
                ego.publish(od)
                ev.timestamp=ev.timestamp_sample=stamp
                source.publish(ev)
                hold=elapsed>24
                valid.publish(Bool(data=not hold))
                state.publish(String(data='HOLD' if hold else 'TRACK'))
                pose.header.stamp=now.to_msg()
                a=-.12 if elapsed<15 else .12
                pose.pose.orientation.z=math.sin(a)
                pose.pose.orientation.w=math.cos(a)
                pose.pose.position.x=.5
                if not hold:
                    reference.publish(pose)
                for topic in ('offboard_control_mode','trajectory_setpoint','vehicle_command'):
                    assert px.count_publishers('/fmu/in/'+topic)==0
                for ex in executors:
                    ex.spin_once(timeout_sec=.003)
                time.sleep(.016)
            if case in ('armed','conflict'):
                assert proc.returncode!=0 and not sent
            else:
                assert proc.returncode==0 and Path(d,'ground.json').exists()
                assert bool(sent)==case.startswith('ev-')
            print('PASS isolated ground fixture',case,'forwarded',len(sent))
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait()


if __name__=='__main__':
    main(sys.argv[1])
