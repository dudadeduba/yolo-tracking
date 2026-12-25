"""Loopback-only PX4 v1.17 + Gazebo X500. No serial devices or LAN access."""
import os
import json
import argparse
from pathlib import Path
import socket
import subprocess as sp
import time
import tempfile
import sys

from pymavlink import mavutil
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from ego_sim import Bridge, rclpy
from run import BLOCKS


def start(dynamic=False):
    if os.getpid() != 1 or socket.if_nameindex() != [(1, 'lo')]:
        raise SystemExit('Run only via bash run.sh in the private PID/network namespace')
    root = Path(tempfile.mkdtemp(dir=HERE.parent/'.ego', prefix='sitl-'))
    print('Output', root)
    build = Path(os.environ['PX4_BUILD']).resolve()
    world = Path(os.environ['PX4_WORLD']).read_text()
    walls = ''
    for i,(x,y,u,v) in enumerate(BLOCKS):
        # The Gazebo origin corresponds to (2.2, 0.65) in the planner map.
        box = f'<geometry><box><size>{u-x} {v-y} 2.5</size></box></geometry>'
        walls += f'<model name="wall{i}"><static>true</static><pose>{(x+u)/2-2.2} {(y+v)/2-.65} 1.25 0 0 0</pose><link name="wall"><collision name="body">{box}</collision><visual name="wall">{box}</visual></link></model>'
    if dynamic:
        from scene import models
        walls=models()
    (root/'world.sdf').write_text(world.replace('</world>', walls+'</world>'))
    def launch(name, args):
        with (root/name).open('w') as f:
            return sp.Popen(args, cwd=root, stdout=f, stderr=sp.STDOUT, stdin=sp.DEVNULL)
    launch('gazebo.log', ['gz','sim','-s','-r','-v','2','world.sdf'])
    time.sleep(1.5)
    # Stock SITL sets joystick-only input after importing environment overrides.
    rc = (build/'etc/init.d-posix/rcS').read_text()
    (root/'rc.test').write_text(rc.replace('param set-default COM_RC_IN_MODE 1',
                                           'param set COM_RC_IN_MODE 3'))
    launch('px4.log',[str(build/'bin/px4'), '-d', '-s', 'rc.test', str(build/'etc')])
    if dynamic:
        launch('planner.log',['ros2','launch',str(HERE.parents[2]/'deploy/host2/meter.launch.py'),'mode:=simulation'])
    else:
        launch('planner.log',['ros2','launch','ego_planner','real_run.launch.py'])
    return root


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('case',choices=['switch','wall','loss','takeoff','dynamic','late','dds','dds_loss','dds_pilot','dds_laptop'],default='switch',nargs='?')
    case = parser.parse_args().case
    disconnect=case=='dds_loss'
    laptop=case=='dds_laptop'
    pilot=case=='dds_pilot' or laptop
    dds=case=='dds' or disconnect or pilot
    dynamic=dds or case in ('dynamic','late')
    root = start(dynamic)
    rclpy.init()
    io = Bridge()
    yaw=0.
    scene=None
    if dynamic:
        from scene import Scene
        scene=Scene(io,late=case=='late')
    if dds:
        from dds_check import TestTransport
        transport=TestTransport(io,root,pilot,laptop)
        scene.cross_at=100  # keep the obstacle out of the way in this test
    link = mavutil.mavlink_connection('udpin:127.0.0.1:14550',source_system=255)
    if not link.wait_heartbeat(timeout=18):
        raise RuntimeError('No SITL heartbeat')
    t0 = time.monotonic()
    last_mode = None
    p = None
    origin = np.array([2.2, .65, 0.])
    goal = np.array([6.1, .35])
    sent = False
    retired = False
    flying = False
    rows = []
    takeover = {'dds_laptop':44,'dds_pilot':44,'dds_loss':35,'dds':44,'late':46,'dynamic':46,'wall':55,'takeoff':15}.get(case,27)
    for i in range((takeover+7)*20):
        t = time.monotonic()-t0
        if i%10 == 0:
            link.mav.heartbeat_send(6,8,0,0,0)
        while (msg:=link.recv_match(blocking=False)) is not None:
            if msg.get_type()=='ATTITUDE':
                yaw=np.pi/2-msg.yaw
            if msg.get_type()=='LOCAL_POSITION_NED':
                p = origin + [msg.y,msg.x,-msg.z]
                v = np.array([msg.vy,msg.vx,-msg.vz])
                last_pos = time.monotonic()
            if msg.get_type() in ('STATUSTEXT','COMMAND_ACK'):
                print(round(t,2), msg)
        mode = link.flightmode
        armed = bool(link.motors_armed())
        if last_mode!=(mode,armed) or i%100==0:
            print(round(t,2), mode, armed, p)
            last_mode = (mode,armed)
        # Simulate a calibrated eight-channel receiver. A brief stick input
        # precedes the mode switch so their effects can be checked separately.
        switch = case not in ('loss','dds_loss') and t>=takeover
        ch5 = 2000 if t>=7 and not switch else 1500
        if pilot and 24<=t and (laptop or t<31):
            ch5=1500
        roll = 1750 if not dds and case!='takeoff' and 21<=t<22 else 1500
        link.mav.rc_channels_override_send(1,1,roll,1500,1500,1500,ch5,1000,1500,1500)
        if flying and (not armed or mode!='OFFBOARD'):
            retired = True
        if armed and mode=='OFFBOARD':
            flying = True
        if p is None:
            if t>5:
                raise RuntimeError('No local position from SITL')
            io.spin_until(t0+(i+1)*.05)
            continue
        if time.monotonic()-last_pos > .3:
            raise RuntimeError('SITL position stale')
        if not dynamic:
            io.feed(p, v, 0., i%4==0)
        if not dynamic and flying and not retired and not switch and not sent and t>=17 and io.cells and abs(p[2]-1)<.22:
            io.send(t, goal)
            sent = True
        ref = io.setpoint() if sent else None
        mask,heading=0xdf8,0.
        if dynamic and t>=(27 if dds else 17) and flying and not switch:
            position,angle=scene.step(t-10 if dds else t,i,p,yaw,hidden=dds and t>=36)
            ref=(position,None)
            mask,heading=0x9f8,float(np.pi/2-angle)
            sent=bool(scene.goals)
        output = t>=4 and not retired and not switch and t<takeover
        transport_row=None
        if dds:
            if pilot and t>=24:
                output=False
            if t>=28:
                if disconnect and t>=takeover and transport.agent.poll() is None:
                    print('Disconnecting isolated DDS Agent at',t)
                    transport.disconnect()
                transport_row=transport.step(t)
                output=False
            else:
                ref=None
        if output:
            # Fixed ENU origin for this Gazebo world, PX4 takes NED positions.
            x,y,z = ref[0]-origin if ref is not None else (p-origin if sent else [0.,0.,2.3 if dds and t<19 else 1.])
            link.mav.set_position_target_local_ned_send(0,1,1,1,mask,y,x,-z,0,0,0,0,0,0,heading,0)
        if 9<t<12 and mode=='OFFBOARD' and not armed and not retired and i%20==0:
            link.mav.command_long_send(1,1,400,0,1,0,0,0,0,0,0)
        rows.append(dict(t=t,p=p.tolist(),v=v.tolist(),armed=armed,mode=mode,ch5=ch5,
                         roll=roll,output=output,ref=ref[0].tolist() if ref else None))
        if transport_row:
            rows[-1]['dds']=transport_row
        if dynamic and ref is not None:
            rows[-1].update(scene.record)
        io.spin_until(t0+(i+1)*.05)
    result = dict(blocks=BLOCKS,case=case,goals=io.sent,splines=io.splines,commands=io.commands,
                  takeover=takeover,rows=rows)
    if dynamic:
        result.update(blocks=[],goals=scene.goals)
    (root/'result.json').write_text(json.dumps(result))
    first = next((r for r in rows if r['t']>=takeover and r['mode']=='POSCTL'),None)
    assert first and first['armed'] and first['p'][2]>.2, 'No airborne transition to Position'
    if dds:
        assert sent and io.splines
        active=[r for r in rows if r.get('dds',{}).get('phase')=='TRACK']
        assert len(active)>20 and active[-1]['p'][0]-active[0]['p'][0]>.2, 'No tracked motion'
        if disconnect:
            assert first['t']<=takeover+4 and first['ch5']==2000
            silent=[r['dds'] for r in rows if r['t']>=takeover]
            assert all(d['reason']=='LINK_LOSS' and d['ned'] is None and d['count']==silent[0]['count'] for d in silent)
            print('DDS loss to Position',round(first['t']-takeover,3),'s')
        else:
            hold=[r['dds'] for r in rows if 40.5<=r['t']<takeover]
            assert hold and all(d['phase']=='HOLD' and d['reason']=='HOLD' and d['ned']==hold[0]['ned'] for d in hold),hold[:1]
            retired=[r['dds'] for r in rows if r['t']>=takeover+1]
            assert retired and all(d['phase']=='EXIT' and d['reason']=='EXIT_MODE' and
                               d['ned'] is None and d['count']==retired[0]['count'] for d in retired)
        print('DDS TRACK samples',len(active),'motion',active[-1]['p'][0]-active[0]['p'][0])
    elif case!='takeoff':
        assert sent and io.splines and any(r['ref'] and r['output'] for r in rows), 'No EGO tracking'
    if pilot:
        waiting=[r for r in rows if 28.2<r['t']<31]
        assert waiting and all(r['mode']=='POSCTL' and not r['output'] and r['dds']['ned'] is None for r in waiting)
        assert all(r['mode']=='OFFBOARD' for r in rows if 32<r['t']<takeover)
        if laptop:
            assert all(r['ch5']==1500 for r in rows if r['t']>=24)
            print('Confirmed both DO_SET_MODE commands with unchanged pilot switch')
        print('Pilot handover, pre-entry heartbeats',transport.pilot.heartbeats)
    else:
        assert all(r['mode']=='OFFBOARD' for r in rows if 12<r['t']<takeover), 'Offboard lost early'
    assert all(r['mode']=='POSCTL' and not r['output'] for r in rows if r['t']>=first['t'])
    if dynamic and not dds:
        from crossing_report import assess
        print(assess(result,case))
        goal=scene.target
    print('PASS',case,'first POSCTL heartbeat',round(first['t'],2),'splines',io.splines,
          'final ENU',np.round(p,2),'goal distance',round(np.linalg.norm(p[:2]-goal),3))
    (HERE/(case+'.json')).write_text(json.dumps(result))


if __name__=='__main__':
    main()
