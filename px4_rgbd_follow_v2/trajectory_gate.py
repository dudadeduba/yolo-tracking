"""EGO trajectory ownership, deadline checks and yaw in vins_world radians."""
import math


def face_target(yaw, body, target, dt, rate=.65):
    dx,dy=target[0]-body[0],target[1]-body[1]
    if math.hypot(dx,dy)<.15:
        return yaw
    error=math.remainder(math.atan2(dy,dx)-yaw,math.tau)
    limit=rate*min(.1,max(0.,dt))
    return math.remainder(yaw+max(-limit,min(limit,error)),math.tau)


class Gate:
    def __init__(self):
        self.begin(0)

    def begin(self, stamp):
        self.goal=stamp
        self.traj=0
        self.cmd=None
        self.last=0
        self.failure=None

    def decision(self, goal, traj):
        if goal!=self.goal or not self.goal or self.failure:
            return
        if traj<=0:
            self.failure='PLANNER_REJECTED'
        elif traj>self.traj:
            self.traj=traj
            self.cmd=None

    def receive(self, stamp, traj, data, ready):
        if not self.goal or not self.traj or traj!=self.traj or stamp<=max(self.goal,self.last):
            return
        if not ready or not all(map(math.isfinite,data)):
            self.failure='INVALID_COMMAND'
            return
        self.cmd=data[:3]
        self.last=stamp

    def status(self, now):
        if not self.goal:
            return 'NO_ACTIVE_GOAL'
        age=now-(self.last or self.goal)
        if age < -50_000_000 or age>(250_000_000 if self.last else 2_000_000_000):
            self.failure=self.failure or ('COMMAND_STALE' if self.last else 'PLAN_TIMEOUT')
        if self.failure:
            return self.failure
        return 'NEW_TRAJECTORY_STREAM' if self.cmd is not None else 'WAIT_TRAJECTORY'
