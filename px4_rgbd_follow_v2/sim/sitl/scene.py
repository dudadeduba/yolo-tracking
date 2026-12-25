"""Synthetic optics and point cloud from a Gazebo-controlled crossing obstacle."""
import math
import subprocess
import time
from pathlib import Path
import numpy as np
from geometry_msgs.msg import PoseStamped,PointStamped,TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Header,String
from tf2_ros import TransformBroadcaster
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from tracking import clear

def models():
    text=''
    for name,size,x,y in [('moving_box','.6 .7 2',1.6,-1.7),('meter','.12 .20 .3',4.05,0)]:
        shape=f'<geometry><box><size>{size}</size></box></geometry>'
        collision=f'<collision name="solid">{shape}</collision>' if name=='moving_box' else ''
        text+=f'<model name="{name}"><static>true</static><pose>{x} {y} 1 0 0 0</pose><link name="body">{collision}<visual name="visual">{shape}</visual></link></model>'
    return text


class Scene:
    def __init__(self,io,late=False):
        self.cross_at=21 if late else 18
        self.io=io
        self.proc=subprocess.Popen([str(Path(__file__).resolve().parents[1]/'.ego/move_scene')],
            stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True)
        self.camera=io.node.create_publisher(PointStamped,'/tracking/target_camera',5)
        self.tf=TransformBroadcaster(io.node)
        self.state='WAIT'
        self.cmd=self.heading=None
        self.goals=[]
        self.box=np.array([3.8,-1.05])
        self.target=np.array([6.25,.65])
        self.hold=None
        self.valid=False
        from std_msgs.msg import Bool
        for typ,name,cb in [(PoseStamped,'reference',lambda m:setattr(self,'cmd',m)),
                            (PoseStamped,'heading',lambda m:setattr(self,'heading',m)),
                            (String,'state',lambda m:setattr(self,'state',m.data)),
                            (Bool,'goal_valid',self.validity)]:
            io.node.create_subscription(typ,'/tracking/'+name,cb,5)
        io.node.create_subscription(PoseStamped,'/goal_pose',self.new_goal,5)

    def new_goal(self,m):
        self.cmd=None
        self.goals.append([m.pose.position.x,m.pose.position.y])

    def validity(self,m):
        self.valid=m.data
        if not self.valid:
            self.cmd=None

    def step(self,t,i,p,yaw,hidden=False):
        io=self.io
        h=Header(frame_id='vins_world',stamp=io.stamp())
        od=Odometry(header=h,child_frame_id='base_link_vins')
        pos=od.pose.pose.position
        pos.x,pos.y,pos.z=map(float,p)
        od.pose.pose.orientation.z=math.sin(yaw/2)
        od.pose.pose.orientation.w=math.cos(yaw/2)
        io.odom.publish(od)
        if i%3==0:
            self.box[1]=-1.05+min(3.5,max(0.,(t-self.cross_at)*.51))
            self.target[1]=.65+min(1.35,max(0.,(t-18)*.055))
            self.proc.stdin.write(f'{self.box[0]-2.2} {self.box[1]-.65} {self.target[0]-2.2} {self.target[1]-.65}\n')
            self.proc.stdin.flush()
            if self.proc.stdout.readline().strip()!='1':
                raise RuntimeError('Gazebo set_pose_vector failed')
            pts=[(self.box[0]+a,self.box[1]+b,z) for a in np.linspace(-.3,.3,7)
                 for b in np.linspace(-.35,.35,8) for z in np.arange(.1,2.01,.15)]
            io.cloud.publish(create_cloud_xyz32(h,pts))
        tf=TransformStamped(header=h,child_frame_id='camera_color_optical_frame')
        tf.transform.translation.x,tf.transform.translation.y,tf.transform.translation.z=map(float,p)
        q=tf.transform.rotation
        c,s=math.cos(yaw/2),math.sin(yaw/2)
        q.x,q.y,q.z,q.w=(-c-s)/2,(c-s)/2,(s-c)/2,(c+s)/2
        self.tf.sendTransform(tf)
        dx,dy=self.target-p[:2]
        a,b=self.box
        visible=not hidden and clear(p[:2],self.target,[[a-.3,b-.35,a+.3,b+.35]]) and abs(math.remainder(math.atan2(dy,dx)-yaw,math.tau))<.65
        camera=PointStamped(header=Header(frame_id=tf.child_frame_id,stamp=h.stamp))
        if visible:
            camera.point.x=float(dx*math.sin(yaw)-dy*math.cos(yaw))
            camera.point.y=float(p[2]-1)
            camera.point.z=float(dx*math.cos(yaw)+dy*math.sin(yaw))
        self.camera.publish(camera)
        def fresh(msg):
            if msg is None: return False
            ts=msg.header.stamp
            return 0 <= io.node.get_clock().now().nanoseconds-ts.sec*10**9-ts.nanosec < 150_000_000
        desired=yaw
        if fresh(self.heading):
            q=self.heading.pose.orientation
            desired=2*math.atan2(q.z,q.w)
        active=self.valid and fresh(self.cmd) and self.state in ('TRACK','SEARCH')
        if active:
            pt=self.cmd.pose.position
            ref=np.array([pt.x,pt.y,pt.z])
            self.hold=None
        else:
            if self.hold is None:
                self.hold=p.copy()
            ref=self.hold
        self.record=dict(state=self.state,active=active,target=self.target.tolist(),box=self.box.tolist(),
                         visible=visible,yaw=yaw,desired=desired,goals=len(self.goals))
        return ref, desired
