"""Exercise the ROS 2 transport only under the isolated Gazebo harness."""
import os
import socket
import subprocess
import sys
from pathlib import Path

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parents[1]))
from px4_link import Px4Link, PositionOutput, PilotHandoff, ModeSwitch


class TestTransport:
    def __init__(self,io,root,pilot=False,laptop=False):
        if (os.getpid()!=1 or socket.if_nameindex()!=[(1,'lo')] or
                os.getenv('ROS_DOMAIN_ID')!='92' or os.getenv('ROS_LOCALHOST_ONLY')!='1'):
            raise RuntimeError('Isolated SITL only')
        agent=Path.home()/'px4_ros_uxrce_dds_ws/agent/bin/MicroXRCEAgent'
        with (root/'agent.log').open('w') as f:
            self.agent=subprocess.Popen([str(agent),'udp4','-p','8888'],stdout=f,stderr=f)
        self.link=Px4Link(io.node)
        self.writer=PositionOutput(self.link)
        self.pilot=PilotHandoff(self.writer) if pilot else None
        self.switch=ModeSwitch(self.link) if laptop else None
        self.last=None

    def disconnect(self):
        self.link.guard.retire('LINK_LOSS')
        self.agent.terminate()
        self.agent.wait(timeout=4)

    def step(self,t):
        g=self.link.guard
        if self.agent.poll() is not None and g.reason!='LINK_LOSS':
            raise RuntimeError('Agent stopped')
        if self.pilot is not None:
            if self.pilot.start is None:
                self.pilot.request()
            if self.switch and t>=44 and self.switch.target=='offboard':
                g.pin('RETURN_TO_PILOT')
                assert self.switch.request('position')
            output=self.pilot.update()
            if self.switch and t>=31 and self.switch.target is None:
                assert self.pilot.heartbeats>20 and self.switch.request('offboard')
            if self.switch and t>=32 and t<44:
                assert self.switch.confirmed() and self.switch.result==0, (t,self.switch.confirmed(),self.switch.result,self.link.status_msg.nav_state)
            if self.switch and t>=45:
                assert self.switch.confirmed() and self.switch.result==0, (t,self.switch.confirmed(),self.switch.result,self.link.status_msg.nav_state)
        elif g.phase=='IDLE':
            if not g.adopt(self.link.now()):
                print('Inputs',g.inputs,'now',self.link.now())
                raise RuntimeError('Handover rejected: '+g.reason)
        if self.pilot is None:
            output=self.writer.update()
        if (g.phase,g.reason)!=self.last:
            self.last=(g.phase,g.reason)
            print(round(t,2),'DDS',self.last,self.writer.count)
        return dict(phase=g.phase,reason=g.reason,count=self.writer.count,
                    ned=list(map(float,output[1].position)) if output else None)
