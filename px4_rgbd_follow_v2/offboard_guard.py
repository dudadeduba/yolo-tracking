"""One-shot handover for an already airborne PX4. Metres, radians and seconds."""
import math
from dataclasses import dataclass


def wrap(angle):
    return math.remainder(angle, math.tau)


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    z: float
    yaw: float

    def finite(self):
        return all(map(math.isfinite,(self.x,self.y,self.z,self.yaw)))

    def distance(self,other):
        return math.hypot(self.x-other.x,self.y-other.y,self.z-other.z)


class Alignment:
    """Fit two level local frames at handover. VINS +Z up, NED +Z down."""
    def __init__(self, world, ned):
        self.world=world
        self.ned=ned
        self.angle=ned.yaw+world.yaw

    def convert(self,p):
        c,s=math.cos(self.angle),math.sin(self.angle)
        dx,dy=p.x-self.world.x,p.y-self.world.y
        return Pose(self.ned.x+c*dx+s*dy,self.ned.y+s*dx-c*dy,
                    self.ned.z-(p.z-self.world.z),wrap(self.angle-p.yaw))


class Guard:
    # Only a new instance can accept another pilot handover after an exit.
    def __init__(self):
        self.phase='IDLE'
        self.reason=''
        self.inputs={}
        self.resets=None
        self.boundary=-math.inf
        self.hold=None
        self.last_ref=None
        self.last_output=None

    def retire(self,reason):
        if self.phase!='EXIT':
            self.phase='EXIT'
            self.reason=reason

    def pin(self,reason):
        if self.phase in ('TRACK','WAIT'):
            self.phase='HOLD'
            self.reason=reason
            self.hold=self.inputs['local'][1]

    def invalidate(self,now):
        self.boundary=max(self.boundary,now)
        self.inputs.pop('ref',None)
        if self.phase=='TRACK':
            self.phase='WAIT'
            self.hold=self.inputs['local'][1]

    def update(self,key,t,value):
        if self.phase=='EXIT':
            return
        if not math.isfinite(t) or (key in self.inputs and t<self.inputs[key][0]):
            self.retire('TIME_REVERSED')
            return
        if key in ('local','odom','ref') and not value.finite():
            if key=='local':
                self.retire('BAD_LOCAL')
            else:
                self.pin('BAD_'+key.upper())
            self.inputs.pop(key,None)
            return
        if key=='ref' and t<=self.boundary:
            return
        self.inputs[key]=(t,value)
        # Latch on reception, even if a second status arrives before the next tick.
        if self.phase=='IDLE':
            return
        if key in ('pilot','mode','airborne') and not value:
            self.retire('EXIT_'+key.upper())
        if key=='resets' and value!=self.resets:
            self.retire('ESTIMATOR_RESET')
        if key=='valid' and not value:
            self.invalidate(t)
        if key=='state':
            if value in ('AT_GOAL','PREDICT','REACQUIRE','SEARCH','WAIT','DEPTH_INVALID'):
                self.invalidate(t)
            elif value!='TRACK':
                self.pin(value)

    def fresh(self,k,now,limit):
        return k in self.inputs and -.05<=now-self.inputs[k][0]<=limit

    def fault(self,now):
        for k,delay in [('mode',.8),('pilot',.8),('airborne',1.4),
                        ('local',.20),('resets',.20)]:
            if not self.fresh(k,now,delay) or self.inputs[k][1] is False:
                return 'INVALID_'+k.upper()

    def adopt(self,now):
        if self.phase!='IDLE':
            raise RuntimeError('Handover already consumed')
        fault=self.fault(now)
        if fault or not self.fresh('odom',now,.25) or abs(self.inputs['odom'][0]-self.inputs['local'][0])>.12:
            self.retire(fault or 'UNSYNCED_ODOM')
            return False
        self.resets=self.inputs['resets'][1]
        self.hold=self.inputs['local'][1]
        self.alignment=Alignment(self.inputs['odom'][1],self.hold)
        self.phase='WAIT'
        self.invalidate(now)
        self.previous=self.hold
        self.last_output=now
        return True

    def tick(self,now):
        if self.phase in ('IDLE','EXIT'):
            return None
        fault=self.fault(now)
        dt=now-self.last_output
        if fault or not 0<=dt<=.22:
            self.retire(fault or 'CLOCK_GAP')
            return None
        self.last_output=now
        local=self.inputs['local'][1]
        if not self.fresh('odom',now,.30):
            self.pin('VINS_TIMEOUT')
        else:
            mapped=self.alignment.convert(self.inputs['odom'][1])
            if mapped.distance(local)>.45 or abs(wrap(mapped.yaw-local.yaw))>.45:
                self.pin('FRAME_DIVERGENCE')
        if not all(self.fresh(k,now,.20) for k in ('valid','state')):
            self.pin('FOLLOW_TIMEOUT')
        if self.phase=='HOLD':
            return self.hold
        if self.inputs['state'][1]!='TRACK' or not self.inputs['valid'][1]:
            self.invalidate(now)
        if not self.fresh('ref',now,.15):
            if self.phase=='TRACK':
                self.pin('REFERENCE_TIMEOUT')
            self.previous=self.hold
            return self.hold
        goal=self.alignment.convert(self.inputs['ref'][1])
        if goal.distance(local)>1.25 or abs(goal.z-local.z)>.5:
            self.pin('SETPOINT_RANGE')
            return self.hold
        # Bound the reference increments. This does not bound actual airspeed.
        p=self.previous
        d=max(1e-9,p.distance(goal))
        scale=min(1.,.65*dt/d)
        delta=wrap(goal.yaw-p.yaw)
        self.previous=Pose(p.x+(goal.x-p.x)*scale,p.y+(goal.y-p.y)*scale,
                           p.z+(goal.z-p.z)*scale,wrap(p.yaw+max(-.65*dt,min(.65*dt,delta))))
        self.phase='TRACK'
        return self.previous
