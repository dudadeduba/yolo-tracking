"""ROS 2 adapters. The caller supplies the output transport, never an arm/mode command."""
import math
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String, Int64
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import (VehicleLocalPosition, VehicleStatus, VehicleLandDetected,
                          FailsafeFlags, OffboardControlMode, TrajectorySetpoint)
from offboard_guard import Guard, Pose


def pose(m):
    q=m.orientation
    if not .99<math.hypot(q.x,q.y,q.z,q.w)<1.01:
        return Pose(math.nan,0.,0.,0.)
    p=m.position
    return Pose(p.x,p.y,p.z,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.z*q.z+q.y*q.y)))


def messages(p,us):
    mode=OffboardControlMode(timestamp=us,position=True)
    msg=TrajectorySetpoint(timestamp=us,position=[float(p.x),float(p.y),float(p.z)],
            yaw=float(p.yaw),yawspeed=math.nan,velocity=[math.nan]*3,
            acceleration=[math.nan]*3,jerk=[math.nan]*3)
    return mode,msg


class Px4Link:
    def __init__(self,node,tracking_node=None):
        self.node=node
        self.guard=Guard()
        self.status_msg=None
        self.preparing=False
        self.saw_offboard=False
        for typ,topic,cb in [
            (VehicleLocalPosition,'vehicle_local_position',self.local),
            (VehicleStatus,'vehicle_status',self.status),
            (VehicleLandDetected,'vehicle_land_detected',self.air),
            (FailsafeFlags,'failsafe_flags',self.rc)]:
            version=getattr(typ,'MESSAGE_VERSION',0)
            topic='/fmu/out/'+topic+(f'_v{version}' if version else '')
            node.create_subscription(typ,topic,cb,qos_profile_sensor_data)
        node=tracking_node if tracking_node is not None else node
        node.create_subscription(Odometry,'/ego/odometry',self.odom,qos_profile_sensor_data)
        node.create_subscription(PoseStamped,'/tracking/reference',self.reference,1)
        for typ,name,key in [(Bool,'goal_valid','valid'),(String,'state','state')]:
            node.create_subscription(typ,'/tracking/'+name,
                    lambda m,k=key:self.guard.update(k,self.now(),m.data),10)
        node.create_subscription(Int64,'/tracking/cancel',lambda m:self.guard.invalidate(self.now()),10)

    def now(self):
        return self.node.get_clock().now().nanoseconds*1e-9

    @staticmethod
    def stamp(m):
        return m.header.stamp.sec+m.header.stamp.nanosec*1e-9

    def status(self,m):
        self.status_msg=m
        if self.preparing:
            if (m.arming_state!=m.ARMING_STATE_ARMED or m.failsafe or m.failsafe_and_user_took_over
                    or m.nav_state not in (m.NAVIGATION_STATE_POSCTL,m.NAVIGATION_STATE_OFFBOARD)
                    or (self.saw_offboard and m.nav_state!=m.NAVIGATION_STATE_OFFBOARD)):
                self.guard.retire('PILOT_CANCEL')
            self.saw_offboard |= m.nav_state==m.NAVIGATION_STATE_OFFBOARD
        self.guard.update('mode',m.timestamp*1e-6,
            m.nav_state==m.NAVIGATION_STATE_OFFBOARD and m.arming_state==m.ARMING_STATE_ARMED
            and not (m.failsafe or m.failsafe_and_user_took_over))

    def rc(self,m):
        if self.preparing and m.manual_control_signal_lost:
            self.guard.retire('RC_LOST')
        self.guard.update('pilot',m.timestamp*1e-6,not m.manual_control_signal_lost)

    def air(self,m):
        if self.preparing and (m.landed or m.ground_contact or m.freefall):
            self.guard.retire('NOT_AIRBORNE')
        self.guard.update('airborne',m.timestamp*1e-6,not (m.landed or m.ground_contact or m.freefall))

    def local(self,m):
        if not (m.xy_valid and m.z_valid and m.v_xy_valid and m.v_z_valid
                and m.heading_good_for_control and not m.dead_reckoning):
            self.guard.inputs.pop('local',None)
            if self.guard.phase!='IDLE' or self.preparing:
                self.guard.retire('LOCAL_INVALID')
            return
        t=m.timestamp*1e-6
        self.guard.update('local',t,Pose(m.x,m.y,m.z,m.heading))
        self.guard.update('resets',t,(m.xy_reset_counter,m.z_reset_counter,m.heading_reset_counter))

    def odom(self,m):
        if m.header.frame_id!='vins_world' or m.child_frame_id!='base_link_vins':
            self.guard.pin('BAD_ODOM_FRAME')
            self.guard.inputs.pop('odom',None)
            return
        self.guard.update('odom',self.stamp(m),pose(m.pose.pose))

    def reference(self,m):
        if m.header.frame_id!='vins_world':
            self.guard.pin('BAD_REFERENCE_FRAME')
            return
        self.guard.update('ref',self.stamp(m),pose(m.pose))

    def output(self):
        now=self.now()
        p=self.guard.tick(now)
        return None if p is None else messages(p,int(now*1e6))


class PositionOutput:
    """Single publisher pair shared by the handover adapter and the SITL test."""
    def __init__(self,link):
        self.link=link
        self.count=0
        self.mode=link.node.create_publisher(OffboardControlMode,'/fmu/in/offboard_control_mode',1)
        self.setpoint=link.node.create_publisher(TrajectorySetpoint,'/fmu/in/trajectory_setpoint',1)

    def exclusive(self):
        for pub in (self.mode,self.setpoint):
            if self.link.node.count_publishers(pub.topic_name)!=1 or pub.get_subscription_count()<1:
                return False
        return True

    def update(self):
        g=self.link.guard
        if not self.exclusive():
            g.retire('DDS_ENDPOINTS')
            return None
        output=self.link.output()
        if output is not None:
            mode,sp=output
            self.setpoint.publish(sp)
            self.mode.publish(mode)
            self.count+=1
        return output


class PilotHandoff:
    """Explicit one-shot window from pilot-controlled Position. No VehicleCommand."""
    def __init__(self,writer):
        self.writer=writer
        self.link=writer.link
        self.start=None
        self.last=None
        self.resets=None
        self.heartbeats=0

    def request(self):
        g=self.link.guard
        if self.start is not None or g.phase!='IDLE':
            raise RuntimeError('Handover already consumed')
        m=self.link.status_msg
        if m is None or m.nav_state!=m.NAVIGATION_STATE_POSCTL:
            g.retire('REQUIRE_POSITION')
            return
        self.start=self.last=self.link.now()
        self.link.preparing=True
        self.resets=g.inputs.get('resets',(None,None))[1]

    def update(self):
        g=self.link.guard
        if self.start is None or g.phase=='EXIT':
            return None
        if not self.link.preparing:
            return self.writer.update()
        now=self.link.now()
        m=self.link.status_msg
        required={'mode':.8,'pilot':.8,'airborne':1.4,'local':.20,'odom':.25,
                  'valid':.20,'state':.20,'resets':.20,'ref':.15}
        if (not self.writer.exclusive() or not 0<=now-self.last<=.2 or not 0<=now-self.start<=12
                or not all(g.fresh(k,now,limit) for k,limit in required.items())
                or not (g.inputs['pilot'][1] and g.inputs['airborne'][1] and g.inputs['valid'][1])
                or g.inputs['resets'][1]!=self.resets or g.inputs['state'][1]!='TRACK'
                or m.arming_state!=m.ARMING_STATE_ARMED or m.failsafe or m.failsafe_and_user_took_over):
            g.retire('HANDOVER_BLOCKED')
            return None
        self.last=now
        if m.nav_state==m.NAVIGATION_STATE_POSCTL:
            self.writer.mode.publish(OffboardControlMode(timestamp=int(now*1e6),position=True))
            self.heartbeats+=1
            return None
        if m.nav_state!=m.NAVIGATION_STATE_OFFBOARD or now-self.start<1.1 or self.heartbeats<10:
            g.retire('UNEXPECTED_MODE')
            return None
        self.link.preparing=False
        if g.adopt(now):
            return self.writer.update()
        return None
