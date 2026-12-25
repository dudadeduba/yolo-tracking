"""Synthetic, isolated ROS test of the actual EV and control executables."""
from pathlib import Path
import socket
import os
import time
import subprocess
import tempfile
import sys
import json
from ground_link import (TOPICS, EV, VISION, VehicleOdometry, Context,
                         SingleThreadedExecutor, rclpy, sensor)
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleCommandAck
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool, String, Int64

HERE = Path(__file__).resolve().parent/'host2'


def exercise(case):
    if os.getpid()!=1 or socket.if_nameindex()!=[(1,'lo')]:
        raise SystemExit('Only run in the isolated test namespace')
    mode = 'hold' if case in ('hold','rc','reset','premature','stale','conflict','slow','abort','moving','ev_gap') else 'follow'
    nodes, executors = [], []
    for domain, local in [(32,'0'),(93,'1')]:
        os.environ['ROS_LOCALHOST_ONLY']=local
        ctx=Context()
        ctx.init(args=[],domain_id=domain,initialize_logging=not nodes)
        node=rclpy.create_node('fixture_'+str(domain),context=ctx)
        nodes.append(node)
        ex=SingleThreadedExecutor(context=ctx)
        ex.add_node(node)
        executors.append(ex)
    px, track = nodes
    topics = {k:px.create_publisher(cls,'/fmu/out/'+name,5) for k,(name,cls,_) in TOPICS.items()}
    data = {k:cls() for k,(_,cls,_) in TOPICS.items()}
    s = data['status']
    s.system_id,s.component_id=5,1
    s.arming_state, s.nav_state, s.pre_flight_checks_pass = 1,2,True
    data['land'].landed=True
    data['rc'].data_source=1
    data['rc'].valid=True
    data['ekf'].cs_ev_pos=True
    data['battery'].connected=True
    data['battery'].remaining=.8
    for k in ('xy_valid','z_valid','v_xy_valid','v_z_valid','heading_good_for_control'):
        setattr(data['pos'],k,True)
    data['pos'].x=2.
    data['pos'].z=-1.
    ev=VehicleOdometry(pose_frame=2,velocity_frame=2,q=[1.,0.,0.,0.],
          position_variance=[.01]*3,orientation_variance=[.01]*3,velocity_variance=[.01]*3)
    od=Odometry()
    od.header.frame_id='vins_world'
    od.child_frame_id='base_link_vins'
    od.pose.pose.orientation.w=1.
    pose=PoseStamped()
    pose.header.frame_id='vins_world'
    pose.pose.orientation.w=1.
    pose.pose.position.x=.6
    source=track.create_publisher(VehicleOdometry,VISION,5)
    body=track.create_publisher(Odometry,'/vins/body_odometry',5)
    if mode=='follow':
        valid=track.create_publisher(Bool,'/tracking/goal_valid',5)
        state=track.create_publisher(String,'/tracking/state',5)
        ref=track.create_publisher(PoseStamped,'/tracking/reference',5)
        track.create_publisher(Int64,'/tracking/cancel',5)
    evs, heartbeats, outputs = [], [], []
    px.create_subscription(VehicleOdometry,EV,lambda m:evs.append(m.timestamp_sample),sensor)
    px.create_subscription(OffboardControlMode,'/fmu/in/offboard_control_mode',heartbeats.append,sensor)
    px.create_subscription(TrajectorySetpoint,'/fmu/in/trajectory_setpoint',outputs.append,sensor)
    commands=[]
    ack=px.create_publisher(VehicleCommandAck,'/fmu/out/vehicle_command_ack',5)
    def handle(m):
        assert m.command==176 and m.param1==1. and m.param2 in (3.,6.)
        assert m.target_system==5 and m.target_component==1 and m.from_external
        commands.append(int(m.param2))
        assert commands in ([6],[6,3])
        denied = (case=='denied' and m.param2==6.) or (case=='exit_denied' and m.param2==3.)
        ack.publish(VehicleCommandAck(timestamp=px.get_clock().now().nanoseconds//1000,
                    command=176,result=2 if denied else 0,target_system=m.source_system,target_component=m.source_component))
        if m.param2==3. and not denied:
            s.nav_state=2
    px.create_subscription(VehicleCommand,'/fmu/in/vehicle_command',handle,sensor)
    if case=='conflict':
        px.create_publisher(TrajectorySetpoint,'/fmu/in/trajectory_setpoint',1)
    with tempfile.TemporaryDirectory() as d:
        Path(d,'mode').write_text(mode)
        clients=[]
        def command(cmd,allowed=True):
            if cmd in ('auto','manual') and allowed:
                argv=[sys.executable,'-u',HERE/'flight_request.py',cmd]
                if cmd=='auto':
                    argv=[sys.executable,HERE.parent/'flight_console.py',*argv]
                clients.append(subprocess.Popen(argv,cwd=d,stdin=subprocess.PIPE,text=True))
                return
            r=subprocess.run([sys.executable,HERE/'flight_request.py',cmd],cwd=d,capture_output=True)
            assert (r.returncode==0)==allowed, (r.stdout,r.stderr)
        def info():
            path=Path(d,mode+'.json')
            return json.loads(path.read_text()) if path.exists() else {}
        def start(role):
            return subprocess.Popen([sys.executable,'-u',HERE/'flight_runtime.py',role],cwd=d)
        relay,control=start('relay'),start(mode)
        dropped = False
        skip_ev = False
        def pump(seconds):
            nonlocal dropped
            end = time.monotonic()+seconds
            while time.monotonic()<end:
                assert control.poll() is None and relay.poll() is None
                now=px.get_clock().now()
                stamp=now.nanoseconds//1000
                for k,m in data.items():
                    m.timestamp=stamp
                    topics[k].publish(m)
                od.header.stamp=now.to_msg()
                body.publish(od)
                ev.timestamp=ev.timestamp_sample=stamp
                if not skip_ev:
                    source.publish(ev)
                if mode=='follow' and not dropped:
                    valid.publish(Bool(data=True))
                    state.publish(String(data='TRACK'))
                    pose.header.stamp=now.to_msg()
                    ref.publish(pose)
                for ex in executors:
                    for i in range(6):
                        ex.spin_once(timeout_sec=0.)
                time.sleep(.052 if case=='slow' else .016)
        def wait(phase,limit):
            end=time.monotonic()+limit
            while info().get('state')!=phase and time.monotonic()<end:
                pump(.05)
            assert info().get('state')==phase, (phase,info())
        try:
            pump(3.8)
            command('auto',False)
            assert evs and not heartbeats and not outputs and not commands and not px.count_publishers('/fmu/in/vehicle_command')
            if case in ('conflict','slow'):
                assert info()['state']==('OTHER_CONTROLLER' if case=='conflict' else 'EV_RATE'),info()
            else:
                wait('WAIT_AIRBORNE_POSITION',3)
                s.arming_state=2
                data['land'].landed=False
                if case=='moving':
                    data['pos'].vx=1.
                    wait('WAIT_STATIONARY',1)
                    command('auto',False)
                    data['pos'].vx=0.
                wait('READY',3)
                assert not heartbeats and not outputs
                if case=='stale':
                    Path(d,'auto').write_text(str(time.monotonic()-5))
                else:
                    command('auto')
                if case=='premature':
                    wait('PREPARING',1)
                    s.nav_state=14
                if case=='abort':
                    wait('PREPARING',1)
                    command('cancel')
                if case in ('stale','premature','abort','denied','no_change'):
                    wait('EXIT',5)
                    assert commands==([6] if case in ('denied','no_change') else [])
                    assert not outputs
                else:
                    wait('WAIT_OFFBOARD',4)
                    pump(.14)
                    assert commands==[6]
                    assert len(heartbeats)>=10 and not outputs
                    s.nav_state=14
                    pump(.6)
                    assert len(outputs)>5,info()
                    if mode=='hold':
                        assert all(list(m.position)==[2.,0.,-1.] for m in outputs)
                    else:
                        assert outputs[-1].position[0]>2.05
                    if case=='loss':
                        dropped=True
                        track.destroy_publisher(ref)
                        wait('HOLD',2)
                        pump(.3)
                        assert list(outputs[-1].position)==[2.,0.,-1.]
                    if case=='cancel':
                        command('cancel')
                        wait('HOLD',1)
                        pump(.3)
                        assert info()['reason']=='OPERATOR_HOLD' and list(outputs[-1].position)==[2.,0.,-1.]
                    if case=='ssh_loss':
                        clients[0].kill()
                        clients[0].wait(timeout=1)
                    elif case=='follow':
                        clients[0].stdin.write('manual\n')
                        clients[0].stdin.flush()
                    elif case in ('hold','exit_denied'):
                        command('manual')
                        if case=='exit_denied':
                            wait('TAKEOVER_REQUIRED',2)
                            pump(.3)
                            assert list(outputs[-1].position)==[2.,0.,-1.]
                            s.nav_state=2
                    elif case=='ev_gap':
                        skip_ev=True
                    elif case=='other_px4':
                        s.system_id=6
                    elif case=='reset':
                        data['pos'].xy_reset_counter=1
                    elif case=='rc':
                        data['rc'].valid=False
                    else:
                        s.nav_state=2
                    wait('EXIT',2)
                    if case=='other_px4':
                        assert info()['reason']=='PX4_ID'
                    if case=='ev_gap':
                        assert info()['reason']=='EV_TIMEOUT'
                        skip_ev=False
                    if case in ('follow','hold','exit_denied','ssh_loss'):
                        assert commands==[6,3], commands
                    pump(.25)
                    before=(len(outputs),len(heartbeats))
                    s.nav_state=14
                    data['rc'].valid=True
                    pump(.35)
                    assert before==(len(outputs),len(heartbeats))
                    command('auto',False)
            for i,cli in enumerate(clients):
                expected = case not in ('premature','abort','denied','no_change','exit_denied','rc','reset','ev_gap','ssh_loss','other_px4')
                assert (cli.wait(timeout=2)==0)==expected,case
            count=len(evs)
            control.terminate()
            control.wait(timeout=3)
            # Keep spinning the real EV relay independently after controller exit.
            for _ in range(12):
                now=px.get_clock().now()
                ev.timestamp=ev.timestamp_sample=now.nanoseconds//1000
                source.publish(ev)
                executors[0].spin_once(timeout_sec=.03)
                time.sleep(.012)
            assert len(evs)>count+5
            print('PASS flight',case,info(),len(evs))
        finally:
            for proc in (control,relay,*clients):
                if proc.poll() is None:
                    proc.terminate()
                    proc.wait(timeout=3)


if __name__=='__main__':
    exercise(sys.argv[1])
