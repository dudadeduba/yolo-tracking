"""Real ROS 2 TF, tracking node and course EGO. Run in test_follow_ros.sh."""
import os
import signal
import subprocess
import time
from types import SimpleNamespace
import numpy as np
import rclpy
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from geometry_msgs.msg import TransformStamped, PoseStamped, PointStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Header, String, Bool
from ego_sim import Bridge, ROOT, FRAME
from target_ros import camera_point


def run():
    io=Bridge()
    node=io.node
    cam=node.create_publisher(PointStamped,'/tracking/target_camera',5)
    tf=TransformBroadcaster(node)
    static=StaticTransformBroadcaster(node)
    states=[]; goals=[]; raw=[]; validity=[]; feedback=[]
    node.create_subscription(String,'/tracking/ego_status',lambda m:feedback.append(m.data),10)
    node.create_subscription(String,'/tracking/state',lambda m:states.append(m.data),10)
    node.create_subscription(Bool,'/tracking/goal_valid',lambda m:validity.append(m.data),10)
    node.create_subscription(PoseStamped,'/goal_pose',lambda m:goals.append(m),10)
    node.create_subscription(PointStamped,'/tracking/target_world',lambda m:raw.append(m),10)
    mount=TransformStamped()
    mount.header=Header(frame_id='base_link_vins',stamp=io.stamp())
    mount.child_frame_id='camera_color_optical_frame'
    mount.transform.translation.x=.1
    q=mount.transform.rotation
    q.x,q.y,q.z,q.w=-.5,.5,-.5,.5
    static.sendTransform(mount)
    def frame(t,visible=True,cloud=True,invalid=False):
        ts=io.stamp()
        od=Odometry()
        od.header=Header(frame_id=FRAME,stamp=ts)
        od.child_frame_id='base_link_vins'
        p=od.pose.pose.position
        p.x,p.y,p.z=2.2,.65,1.
        od.pose.pose.orientation.w=1.
        io.odom.publish(od)
        tr=TransformStamped()
        tr.header=od.header
        tr.child_frame_id=od.child_frame_id
        tr.transform.translation.x,tr.transform.translation.y,tr.transform.translation.z=p.x,p.y,p.z
        tr.transform.rotation.w=1.
        tf.sendTransform(tr)
        if cloud and t%4==0:
            io.cloud_msg.header.stamp=ts
            io.cloud.publish(io.cloud_msg)
        z=4.75+min(.7,t*.008)
        est=SimpleNamespace(reason='OK' if visible else 'LOCK_LOST',
                            target=SimpleNamespace(box=(300,220,340,260)),depth=SimpleNamespace(raw_m=z))
        if invalid:
            est.reason='JUMP_REJECTED'
        cam.publish(camera_point(Header(frame_id=mount.child_frame_id,stamp=ts),est,[500,0,320,0,500,240]))
        io.spin_until(time.monotonic()+.048)
    for _ in range(170):
        frame(0,False)
        if io.cells and io.goal.get_subscription_count()>=2 and states and states[-1]=='WAIT':
            break
    else:
        raise RuntimeError(('startup',states[-4:],io.cells,io.goal.get_subscription_count()))
    for i in range(110):
        frame(i,not 48<=i<68)
    print('states',list(dict.fromkeys(states)),'goals',[(round(g.pose.position.x,2),round(g.pose.position.y,2)) for g in goals],
          'splines',io.splines,'commands',io.commands)
    assert 'SEARCH' in states and 'REACQUIRE' in states and states[-1]=='TRACK'
    assert abs(raw[-1].point.x-7.75)<1e-5 and abs(raw[-1].point.y-.65)<1e-5
    assert 'NEW_TRAJECTORY_STREAM' in feedback,feedback[-5:]
    assert len(goals)>=2 and io.splines and io.commands
    assert all(g.header.frame_id==FRAME and g.pose.position.z==1 for g in goals)
    assert all((b.header.stamp.sec-a.header.stamp.sec)+(b.header.stamp.nanosec-a.header.stamp.nanosec)*1e-9>=.99
               for a,b in zip(goals,goals[1:]))
    for i in range(68):
        frame(i,False)
    assert states[-1]=='HOLD' and not validity[-1],states[-1]
    count=len(goals)
    stopped=io.commands
    for i in range(10):
        frame(i)
    assert len(goals)==count and not validity[-1]
    assert feedback[-1]=="NO_ACTIVE_GOAL"
    assert io.commands==stopped, "raw trajectory still running after HOLD"
    from std_srvs.srv import Trigger
    reset=node.create_client(Trigger,'/tracking/reset')
    assert reset.wait_for_service(timeout_sec=2.)
    req=reset.call_async(Trigger.Request())
    io.spin_until(time.monotonic()+.2)
    assert req.done() and req.result().success
    for i in range(12):
        frame(i)
    assert states[-1]=='TRACK'
    for i in range(12):
        frame(i,invalid=True)
    assert states[-1]=='DEPTH_INVALID' and not validity[-1]
    for i in range(20):
        frame(i,cloud=False)
    assert states[-1]=='WAIT_CLOUD' and not validity[-1],states[-1]
    io.spin_until(time.monotonic()+.65)
    assert states[-1]=='CAMERA_TIMEOUT' and not validity[-1],states[-1]
    print('PASS reset and stream timeout')
    print('PASS target -> TF -> Kalman -> dynamic EGO goals -> trajectory, loss -> HOLD')
    node.destroy_node()


if __name__=='__main__':
    if os.getpid()!=1 or os.getenv('ROS_DOMAIN_ID')!='91':
        raise RuntimeError('Use test_follow_ros.sh')
    rclpy.init()
    children=[]
    with (ROOT/'.ego/follow_interface.log').open('w') as log:
        try:
            for cmd in (['ros2','launch','ego_planner','real_run.launch.py'],
                        ['python3','-u','../follow_node.py','--ros-args','-p','monitor_ego:=true','-r','/tracking/goal_preview:=/goal_pose']):
                children.append(subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
            run()
            assert all(c.poll() is None for c in children)
        finally:
            for c in children:
                if c.poll() is None:
                    c.send_signal(signal.SIGINT)
            for c in children:
                try:
                    c.wait(4)
                except subprocess.TimeoutExpired:
                    os.killpg(c.pid,signal.SIGKILL)
            rclpy.shutdown()
