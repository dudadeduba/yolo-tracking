"""ROS 2 target -> world -> stand-off PoseStamped. No flight-control publisher."""
from collections import deque
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener, TransformException
from geometry_msgs.msg import PointStamped, PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy
from std_msgs.msg import Bool, String, Int64, Int64MultiArray
from trajectory_gate import Gate, face_target
from std_srvs.srv import Trigger
from follow_world import FollowWorld, transform_point, observation_goal

WORLD = 'vins_world'
COLOR = 'camera_color_optical_frame'


def stamp(msg):
    return Time.from_msg(msg.header.stamp).nanoseconds


def xyz(p):
    return np.array([p.x,p.y,p.z])


def point_msg(ts, coords):
    msg=PointStamped()
    msg.header.frame_id=WORLD
    msg.header.stamp=ts
    msg.point.x,msg.point.y,msg.point.z=map(float,coords)
    return msg


class FollowNode(Node):
    def __init__(self):
        super().__init__('meter_follow')
        self.distance=self.declare_parameter('distance_m',2.2).value
        if not math.isfinite(self.distance) or self.distance<=.25:
            raise ValueError('distance_m must exceed .25')
        self.tf=Buffer()
        self.listener=TransformListener(self.tf,self)
        for typ,topic,cb in [(PointStamped,'/tracking/target_camera',self.camera),
                             (Odometry,'/ego/odometry',self.odom),
                             (PointCloud2,'/ego/depth_cloud_world',self.cloud)]:
            self.create_subscription(typ,topic,cb,qos_profile_sensor_data)
        self.raw=self.create_publisher(PointStamped,'/tracking/target_world',5)
        self.filtered=self.create_publisher(PointStamped,'/tracking/filtered_world',5)
        self.goal=self.create_publisher(PoseStamped,'/tracking/goal_preview',5)
        self.state=self.create_publisher(String,'/tracking/state',5)
        self.valid=self.create_publisher(Bool,'/tracking/goal_valid',5)
        self.monitor=self.declare_parameter('monitor_ego',False).value
        self.gate=Gate()
        self.reference=self.create_publisher(PoseStamped,'/tracking/reference',1)
        self.heading=self.create_publisher(PoseStamped,'/tracking/heading',1)
        if self.monitor:
            self.cancel=self.create_publisher(Int64,'/tracking/cancel',10)
            self.create_subscription(Int64MultiArray,'/tracking/decision',self.decision,10)
            from quadrotor_msgs.msg import PositionCommand
            self.create_subscription(PositionCommand,'/drone_0_planning/pos_cmd',self.command,qos_profile_sensor_data)
            self.feedback=self.create_publisher(String,'/tracking/ego_status',5)
        self.create_service(Trigger,'/tracking/reset',self.reset_call)
        self.reset()
        self.create_timer(.025,self.tick)
        self.create_timer(.025,self.guide)

    def reset(self):
        self.core=FollowWorld(self.distance)
        self.queue=deque(maxlen=20)
        self.last_stamp=self.pose_stamp=self.cloud_stamp=self.processed=0
        self.body=self.points=None
        self.status=''
        self.last_plan=-math.inf
        self.last_mode=None
        self.halted=False
        self.depth_invalid=False
        self.last_rx=0.
        self.yaw=None
        self.yaw_time=time.monotonic()
        self.report('WAIT')

    def decision(self,msg):
        if len(msg.data)==2:
            self.gate.decision(*msg.data)

    def command(self,msg):
        data=[*xyz(msg.position),*xyz(msg.velocity),*xyz(msg.acceleration)]
        self.gate.receive(stamp(msg),msg.trajectory_id,data,
                          msg.header.frame_id==WORLD and msg.trajectory_flag==1)

    def guide(self):
        now=self.get_clock().now()
        if self.monitor:
            feedback=self.gate.status(now.nanoseconds)
            self.feedback.publish(String(data=feedback))
            if self.gate.failure:
                return self.stop(feedback)
        center=self.core.center()
        if self.halted or center is None or self.body is None or self.depth_invalid:
            return
        if not 0 <= now.nanoseconds-self.processed <= 400_000_000:
            return
        mono=time.monotonic()
        self.yaw=face_target(self.yaw,self.body,center,mono-self.yaw_time)
        self.yaw_time=mono
        msg=PoseStamped()
        msg.header.frame_id=WORLD
        msg.header.stamp=now.to_msg()
        msg.pose.orientation.z=math.sin(self.yaw/2)
        msg.pose.orientation.w=math.cos(self.yaw/2)
        msg.pose.position.x,msg.pose.position.y,msg.pose.position.z=map(float,self.body)
        self.heading.publish(msg)
        if self.monitor and feedback=='NEW_TRAJECTORY_STREAM' and self.gate.goal:
            msg.pose.position.x,msg.pose.position.y,msg.pose.position.z=map(float,self.gate.cmd)
            self.reference.publish(msg)

    def reset_call(self, request, response):
        self.reset()
        response.success=True
        return response

    def report(self, state, valid=False):
        if state!=self.status:
            self.get_logger().info(state)
            self.status=state
        self.state.publish(String(data=state))
        self.valid.publish(Bool(data=valid))
        if not valid:
            self.core.sent=None
            if self.monitor and self.gate.goal:
                self.cancel.publish(Int64(data=self.get_clock().now().nanoseconds))
            self.gate.begin(0)

    def stop(self, why):
        self.halted=True
        self.queue.clear()
        self.report(why)

    def odom(self,msg):
        p=xyz(msg.pose.pose.position)
        if msg.header.frame_id!=WORLD or msg.child_frame_id!='base_link_vins' or not np.isfinite(p).all():
            self.stop('BAD_ODOM')
        elif stamp(msg)>self.pose_stamp:
            q=msg.pose.pose.orientation
            if not .99<math.hypot(q.x,q.y,q.z,q.w)<1.01:
                return self.stop('BAD_ODOM')
            if self.yaw is None or time.monotonic()-self.yaw_time>.4:
                self.yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
                self.yaw_time=time.monotonic()
            self.body,self.pose_stamp=p,stamp(msg)

    def cloud(self,msg):
        if msg.header.frame_id!=WORLD:
            return self.stop('BAD_CLOUD_FRAME')
        if stamp(msg)<=self.cloud_stamp:
            return
        try:
            pts=read_points_numpy(msg,field_names=['x','y','z']).reshape(-1,3)
            self.points=pts[np.isfinite(pts).all(axis=1)]
            self.cloud_stamp=stamp(msg)
        except (AssertionError,ValueError,KeyError,TypeError):
            self.stop('BAD_CLOUD')

    def camera(self,msg):
        if self.halted:
            return
        ts=stamp(msg)
        if msg.header.frame_id!=COLOR or ts<=0 or not np.isfinite(xyz(msg.point)).all():
            return self.stop('BAD_CAMERA')
        if ts<=self.last_stamp or (msg.point.z<0 and msg.point.z!=-2.):
            return self.stop('RESET_REQUIRED')
        self.last_stamp=ts
        self.last_rx=time.monotonic()
        self.queue.append(msg)

    def tick(self):
        if self.halted:
            return self.report(self.status)
        now=self.get_clock().now().nanoseconds
        def fresh(ts,limit):
            return ts>0 and -50_000_000<=now-ts<=limit
        if not self.last_stamp:
            return self.report('WAIT_CAMERA')
        if not fresh(self.last_stamp,400_000_000) or time.monotonic()-self.last_rx>.4:
            return self.stop('CAMERA_TIMEOUT')
        if not fresh(self.pose_stamp,400_000_000):
            if self.processed:
                return self.stop('POSE_TIMEOUT')
            self.queue.clear()
            return self.report('WAIT_POSE')
        while self.queue:
            msg=self.queue[0]
            ts=stamp(msg)
            if not fresh(ts,400_000_000):
                if self.processed:
                    return self.stop('TF_TIMEOUT')
                self.queue.popleft()
                continue
            try:
                tf=self.tf.lookup_transform(WORLD,COLOR,Time.from_msg(msg.header.stamp)).transform
            except TransformException:
                break  # wait for the next VINS pose without blocking TF callbacks
            self.queue.popleft()
            q=tf.rotation
            self.depth_invalid=msg.point.z==-2.
            world=None
            if msg.point.z>0:
                try:
                    world=transform_point(xyz(msg.point),xyz(tf.translation),[q.x,q.y,q.z,q.w])
                except ValueError:
                    return self.stop('BAD_TF')
                self.raw.publish(point_msg(msg.header.stamp,world))
            self.core.observe(ts*1e-9,world)
            self.processed=ts
            if self.core.track.state=='HOLD':
                return self.stop('HOLD')
            center=self.core.center()
            if center is not None:
                self.filtered.publish(point_msg(msg.header.stamp,center))
        if not self.processed:
            return self.report('WAIT_TF')
        if not fresh(self.processed,400_000_000):
            return self.stop('TF_TIMEOUT')
        if self.depth_invalid:
            return self.report("DEPTH_INVALID")
        mode=self.core.track.state
        center=self.core.center()
        if center is None:
            return self.report(mode)
        if not fresh(self.cloud_stamp,500_000_000) or not len(self.points):
            return self.report('WAIT_CLOUD')
        t=now*1e-9
        if (self.status in ('TRACK','SEARCH','AT_GOAL','NO_GOAL') and
                mode==self.last_mode and t-self.last_plan<.2):
            return self.report(self.status,self.status in ('TRACK','SEARCH'))
        self.last_plan,self.last_mode=t,mode
        goal=observation_goal(self.body,center,self.points,self.distance)
        if goal is None:
            return self.report('NO_GOAL')
        if np.linalg.norm(goal-self.body)<.2:
            return self.report('AT_GOAL')
        if self.monitor and self.gate.status(now)=='WAIT_TRAJECTORY':
            return self.report(mode,True)
        if self.monitor and self.gate.failure:
            return self.stop(self.gate.failure)
        send=self.core.should_send(t,goal)
        if not send and self.core.sent is None:
            self.last_plan=-math.inf
            return self.report(mode,False)
        self.report(mode,True)
        if send:
            msg=PoseStamped()
            msg.header.frame_id=WORLD
            msg.header.stamp=self.get_clock().now().to_msg()
            msg.pose.position.x,msg.pose.position.y,msg.pose.position.z=map(float,goal)
            yaw=math.atan2(center[1]-goal[1],center[0]-goal[0])
            msg.pose.orientation.z=math.sin(yaw/2)
            msg.pose.orientation.w=math.cos(yaw/2)
            self.gate.begin(stamp(msg))
            self.goal.publish(msg)


if __name__=='__main__':
    rclpy.init()
    node=FollowNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
