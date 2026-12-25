"""Disarmed-only checks. The sole optional FMU input is validated external vision."""
from collections import deque
import csv
import json
import math
import os
from pathlib import Path
import sys
import time
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data as sensor
from px4_msgs.msg import (VehicleOdometry, EstimatorStatusFlags, BatteryStatus, ManualControlSetpoint,
                          VehicleStatus, VehicleLandDetected, VehicleLocalPosition, FailsafeFlags)
from px4_link import Px4Link, messages
from offboard_guard import Alignment, Pose, wrap

EV='/fmu/in/vehicle_visual_odometry'
VISION='/tracking/vision_input'
TOPICS={
    'status':('vehicle_status_v1',VehicleStatus,.85),
    'land':('vehicle_land_detected',VehicleLandDetected,1.5),
    'rc':('manual_control_setpoint',ManualControlSetpoint,.45),
    'flags':('failsafe_flags',FailsafeFlags,.85),
    'pos':('vehicle_local_position_v1',VehicleLocalPosition,.25),
    'ekf':('estimator_status_flags',EstimatorStatusFlags,1.5),
    'battery':('battery_status_v1',BatteryStatus,2.5),
}
SCHEDULE={
    'shadow':[(0,'机体固定，目标正前方约 3 m'),(6,'缓移目标到画面右侧 70 cm 后停住'),
              (14,'缓移目标到中心左侧 70 cm 后停住'),(23,'完全遮住目标直到结束')],
    'ev-check':[(0,'记下飞机原位，保持机头方向'),(5,'沿机头向前平移 0.5 m，停住'),
                (12,'从当前位置向机身右侧移动 0.5 m，停住'),(19,'竖直抬高约 0.3 m，停住'),
                (26,'回原位，保持机头方向')],
    'ev-preflight':[(0,'未解锁，保持 Position 档，机体静止')],
    'rc':[(0,'保持未解锁，拨到 Position'),(6,'拨到 Altitude'),(12,'拨回 Position')],
}
DURATION={'shadow':31,'ev-check':34,'ev-preflight':15,'rc':19}


def require(ok,why):
    if not ok:
        raise RuntimeError(why)


def valid_ev(m,now,previous):
    sample=m.timestamp_sample/1e6
    if not (previous<sample and -.03<=now-sample<=.25 and -.03<=now-m.timestamp/1e6<=.25):
        return False
    if not (m.quality>=0 and m.pose_frame==m.POSE_FRAME_FRD and .99<math.hypot(*m.q)<1.01 and
            all(math.isfinite(x) for x in m.position)):
        return False
    variances=[*m.position_variance,*m.orientation_variance]
    if m.velocity_frame==m.VELOCITY_FRAME_FRD:
        if not all(math.isfinite(x) for x in m.velocity):
            return False
        variances.extend(m.velocity_variance)
    elif m.velocity_frame!=m.VELOCITY_FRAME_UNKNOWN or not all(math.isnan(x) for x in m.velocity):
        return False
    return all(math.isfinite(x) and x>0 for x in variances)


def relative(p,base,right_sign):
    x,y=p.x-base.x,p.y-base.y
    c,s=math.cos(base.yaw),math.sin(base.yaw)
    return (x*c+y*s,right_sign*(y*c-x*s),-right_sign*(p.z-base.z))


def assess(case,rows):
    def window(a,b):
        selected=[r for r in rows if a<=r['t']<b]
        require(len(selected)>=(b-a)*5,'采样不足')
        return selected
    def median(a,b,key):
        import statistics
        values=[r[key] for r in window(a,b) if r.get(key) is not None]
        require(len(values)>=(b-a)*5,'缺少有效样本 '+key)
        return statistics.median(values)
    if case=='rc':
        for a,mode in [(3,VehicleStatus.NAVIGATION_STATE_POSCTL),
                       (9,VehicleStatus.NAVIGATION_STATE_ALTCTL),(16,VehicleStatus.NAVIGATION_STATE_POSCTL)]:
            require(all(r['nav']==mode for r in window(a,a+2)),f'第 {a} 秒拨杆反馈不符')
    elif case=='shadow':
        for a,sign in [(10,1),(19,-1)]:
            angle=median(a,a+2,'yaw_delta')
            print('NED 相对航向 °',round(math.degrees(angle),1))
            require(.07<angle*sign<1.,'目标方向与 NED 航向不符')
        require(all(r['north'] is None and not r['ref_live'] and not r['valid'] and r['state'] in ('HOLD','RESET_REQUIRED')
                    for r in window(28,30)),'遮挡后仍有输出或未锁定')
    elif case=='ev-check':
        for axis,a,b,expected in [('forward',9,11,.5),('right',16,18,.5),('up',23,25,.3)]:
            for source in ('vins','px4'):
                measured=median(a,b,source+'_'+axis)
                print(source,axis,round(measured,3))
                require(abs(measured-expected)<.20,source+' '+axis+' 位移或符号异常')
        for source in ('vins','px4'):
            require(math.hypot(*(median(31,33,source+'_'+k) for k in ('forward','right','up')))<.25,
                    source+' 回原位误差过大')
    elif case=='ev-preflight':
        require(all(r['ready'] for r in rows),'飞前标志、电池或 Position 模式未满足')
        require(all(r['heading_ok'] for r in rows),'航向尚未就绪，禁止据此交接控制')
        require(max(r['difference'] for r in rows)<.25,'静止时两套定位偏差过大')
        for source in ('vins','px4'):
            require(max(math.hypot(*(r[source+'_'+k] for k in ('forward','right','up'))) for r in rows)<.2,
                    source+' 静止漂移过大')
    if case.startswith('ev-'):
        require(all(r['ev_pos'] and r['pos_ok'] for r in rows),'外部视觉水平位置标志或本地定位无效')
        require(max(r['yaw_error'] for r in rows)<math.radians(15),'航向变化不一致')
        require(max(r['difference'] for r in rows)<.4,'VINS 与 PX4 位移不一致')
        require(rows[-1]['sent']-rows[0]['sent']>=10*(rows[-1]['t']-rows[0]['t']),'视觉里程计输出不足 10 Hz')


class Bench:
    def __init__(self,case,px,tracking):
        self.case,self.px,self.tracking=case,px,tracking
        self.data={}
        self.positions=deque(maxlen=40)
        self.bodies=deque(maxlen=40)
        self.required=['status','land','flags','rc']
        if case.startswith('ev-'):
            self.required+=['pos','ekf']
        if case=='ev-preflight':
            self.required.append('battery')
        for k in self.required:
            topic,typ,_=TOPICS[k]
            px.create_subscription(typ,'/fmu/out/'+topic,lambda m,k=k:self.receive(k,m),sensor)
        self.link=Px4Link(px,tracking) if case=='shadow' else None
        self.vision=None
        self.sample=0
        self.sent=0
        self.started=None
        self.reset=None
        self.origin=None
        self.boot=time.monotonic()
        self.next_check=0
        self.next_row=0
        self.rows=[]
        self.prompts=list(SCHEDULE[case])
        if case.startswith('ev-'):
            tracking.create_subscription(VehicleOdometry,VISION,self.vision_cb,sensor)

    def now(self):
        return self.px.get_clock().now().nanoseconds*1e-9

    def receive(self,key,m):
        if key in self.data and m.timestamp<=self.data[key].timestamp:
            if m.timestamp<self.data[key].timestamp:
                raise RuntimeError(key+' 时间戳倒退')
            return
        if key=='status':
            require(m.arming_state==m.ARMING_STATE_DISARMED and m.nav_state!=m.NAVIGATION_STATE_OFFBOARD,
                    '必须未解锁且不在 Offboard')
        if key=='land':
            require(m.landed,'PX4 未报告着陆')
        if key=='flags':
            require(not m.manual_control_signal_lost,'手动输入丢失')
        if key=='rc':
            require(m.valid and m.data_source==m.SOURCE_RC,'未接收到实体遥控器输入')
        if key=='pos':
            self.positions.append((m.timestamp*1e-6,m))
        self.data[key]=m

    def fresh(self):
        now=self.now()
        return all(k in self.data and -.05<=now-self.data[k].timestamp/1e6<=TOPICS[k][2]
                   for k in self.required)

    def endpoints(self):
        for k in self.required:
            require(self.px.count_publishers('/fmu/out/'+TOPICS[k][0])==1,'飞控数据源异常 '+k)
        for name in ('offboard_control_mode','trajectory_setpoint','vehicle_command'):
            require(self.px.count_publishers('/fmu/in/'+name)==0,'已有控制发布者 '+name)
        if self.case.startswith('ev-'):
            require(self.px.count_publishers(EV)==int(self.vision is not None),'视觉里程计发布者冲突')
            require(self.tracking.count_publishers(VISION)==1,'课程视觉里程计发布者异常')
            if self.vision is not None:
                require(self.vision.get_subscription_count()==1,'需要唯一的 PX4 视觉输入订阅者')

    def vision_cb(self,m):
        if self.vision is None:
            return
        require(self.fresh(),'遥测超时，停止 EV')
        require(valid_ev(m,self.now(),self.sample),'视觉输入时间、姿态、速度或方差无效')
        if self.reset is not None:
            require(m.reset_counter==self.reset,'VINS 重置')
        self.reset=m.reset_counter
        if self.px.count_publishers(EV)!=1:
            raise RuntimeError('视觉里程计发布者冲突')
        if self.vision.get_subscription_count()!=1:
            require(self.sent==0,'PX4 视觉订阅中断')
            return
        if self.sample:
            require(m.timestamp_sample/1e6-self.sample<=.30,'视觉里程计输入断流')
        self.sample=m.timestamp_sample/1e6
        self.vision.publish(m)
        self.sent+=1

    def odometry(self,m):
        if m.header.frame_id!='vins_world' or m.child_frame_id!='base_link_vins':
            raise RuntimeError('VINS 坐标系不匹配')
        from px4_link import pose
        stamp=Px4Link.stamp(m)
        require(not self.bodies or stamp>self.bodies[-1][0],'VINS 时间未递增')
        self.bodies.append((stamp,pose(m.pose.pose)))

    def sample_row(self,now):
        status=self.data['status']
        row=dict(nav=status.nav_state)
        if self.case=='rc':
            return row
        if self.case=='shadow':
            g=self.link.guard
            if not all(g.fresh(k,now,limit) for k,limit in [('odom',.30),('state',.2),('valid',.2)]):
                return None
            body=g.inputs['odom'][1]
            state,valid=g.inputs['state'][1],g.inputs['valid'][1]
            require(body.finite(),'VINS 非有限值')
            row.update(state=state,valid=valid,ref_live=g.fresh('ref',now,.15),north=None,east=None,down=None,yaw_delta=None)
            if state=='TRACK' and valid and g.fresh('ref',now,.15):
                if self.origin is None:
                    # Bench only. Fixed virtual NED origin at the camera rig, initial heading north.
                    self.origin=Alignment(body,Pose(0.,0.,0.,0.))
                ref=self.origin.convert(g.inputs['ref'][1])
                _,sp=messages(ref,int(now*1e6))
                row.update(north=float(sp.position[0]),east=float(sp.position[1]),down=float(sp.position[2]),
                           yaw_delta=float(sp.yaw))
            elif self.started is None:
                return None
            return row
        ekf=self.data['ekf']
        if not self.bodies or not self.positions or now-self.sample>.30:
            return None
        # Match at the earlier stream watermark. The latest samples may belong to
        # different instants even if they were delivered in the same spin cycle.
        ts=min(self.bodies[-1][0],self.positions[-1][0])
        tw,world=min(self.bodies,key=lambda item:abs(item[0]-ts))
        tp,pos=min(self.positions,key=lambda item:abs(item[0]-ts))
        if not -.05<=now-ts<=.30 or abs(tw-tp)>.05:
            return None
        row['pair_ms']=1000*(tp-tw)
        local=Pose(pos.x,pos.y,pos.z,pos.heading)
        good=(world.finite() and local.finite() and pos.xy_valid and pos.z_valid and
              pos.v_xy_valid and pos.v_z_valid and not pos.dead_reckoning)
        ev=ekf.cs_ev_pos and not ekf.cs_ev_yaw_fault
        if not (good and ev):
            return None
        resets=(pos.xy_reset_counter,pos.z_reset_counter,pos.heading_reset_counter)
        if not self.origin:
            self.origin=(world,local,resets)
        require(self.origin[2]==resets,'PX4 估计器发生重置')
        a=relative(world,self.origin[0],-1)
        b=relative(local,self.origin[1],1)
        row.update(ev_pos=ev,pos_ok=good,heading_ok=pos.heading_good_for_control,sent=self.sent,
                   difference=math.dist(a,b),yaw_error=abs(wrap(local.yaw-self.origin[1].yaw+world.yaw-self.origin[0].yaw)))
        for k,x,y in zip(('forward','right','up'),a,b):
            row['vins_'+k]=x
            row['px4_'+k]=y
        if self.case=='ev-preflight':
            f=self.data['flags']
            bat=self.data['battery']
            row.update(remaining=bat.remaining,ready=bool(status.pre_flight_checks_pass and
                status.nav_state==status.NAVIGATION_STATE_POSCTL and not status.failsafe and
                not status.failure_detector_status and not f.local_position_invalid and
                not f.local_velocity_invalid and not f.battery_warning and not f.battery_unhealthy and
                not f.geofence_breached and not f.attitude_invalid and not f.angular_velocity_invalid and
                bat.connected and not bat.warning and not bat.faults and .35<=bat.remaining<=1.))
        return row

    def step(self):
        t=time.monotonic()
        if self.started is None and t-self.boot>100:
            raise RuntimeError('启动超时，检查 Agent、VINS、EKF 外部视觉和跟踪输出')
        if not self.fresh():
            require(self.started is None and self.vision is None and t-self.boot<12,
                    '遥测缺失或时钟异常 '+str(list(self.data)))
            return False
        if self.sent and self.now()-self.sample>.30:
            raise RuntimeError('视觉里程计过期')
        if t>=self.next_check:
            if self.case.startswith('ev-') and self.vision is None:
                if not self.tracking.count_publishers(VISION) or t-self.boot<2:
                    return False
                self.endpoints()
                self.vision=self.px.create_publisher(VehicleOdometry,EV,5)
                print('EV relay enabled. DISARMED ONLY',flush=True)
                self.next_check=t+3
            else:
                self.endpoints()
                self.next_check=t+.25
        if t<self.next_row:
            return False
        self.next_row=t+.05
        row=self.sample_row(self.now())
        if row is None:
            require(self.started is None,'数据断流或定位失效')
            return False
        if self.started is None:
            self.started=t
        elapsed=t-self.started
        while self.prompts and elapsed>=self.prompts[0][0]:
            print(f'>>> {elapsed:.1f}s {self.prompts.pop(0)[1]}',flush=True)
        self.rows.append(dict(t=round(elapsed,4),**row))
        return elapsed>=DURATION[self.case]


def run(case):
    from nav_msgs.msg import Odometry
    nodes=[]
    contexts=[]
    executors=[]
    try:
        for domain,local in [(32,'0'),(93,'1')]:
            os.environ['ROS_LOCALHOST_ONLY']=local
            ctx=Context()
            ctx.init(args=[],domain_id=domain,initialize_logging=not contexts)
            contexts.append(ctx)
            node=rclpy.create_node('meter_ground_'+str(domain),context=ctx,
                                   start_parameter_services=False,enable_rosout=False)
            nodes.append(node)
            ex=SingleThreadedExecutor(context=ctx)
            ex.add_node(node)
            executors.append(ex)
        bench=Bench(case,*nodes)
        if case.startswith('ev-'):
            nodes[1].create_subscription(Odometry,'/vins/body_odometry',bench.odometry,sensor)
        print('等待 PX4 遥测和相机初始化，请保持未解锁。',flush=True)
        while True:
            for ex in executors:
                ex.spin_once(timeout_sec=.001)
            if bench.step():
                break
        with Path('ground.csv').open('w') as out:
            writer=csv.DictWriter(out,fieldnames=list(bench.rows[0]))
            writer.writeheader()
            writer.writerows(bench.rows)
        assess(case,bench.rows)
        Path('ground.json').write_text(json.dumps(dict(case=case,rows=len(bench.rows),ev_sent=bench.sent,
                                                 final=bench.rows[-1]),allow_nan=False,indent=2))
        print('PASS',case,'ground only',bench.rows[-1],flush=True)
    finally:
        for ex in executors:
            ex.shutdown()
        for node in nodes:
            node.destroy_node()
        for ctx in reversed(contexts):
            ctx.try_shutdown()


if __name__=='__main__':
    run(sys.argv[1])
