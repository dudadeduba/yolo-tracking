"""Horizontal world coordinates in metres, timestamps in seconds. Offline prototype."""
import math
import numpy as np
from numpy.linalg import norm


def world_point(position, yaw, forward, right):
    """Level camera at vehicle centre. World yaw is CCW from +X."""
    c, s = math.cos(yaw), math.sin(yaw)
    return np.asarray(position) + [c*forward+s*right, s*forward-c*right]


class Track:
    """Constant velocity Kalman filter. Each call receives one synchronized frame."""
    def __init__(self):
        self.x = None
        self.anchor = None
        self.state = 'WAIT'
        self.hits = 0
        self.last = None
        self.time = None
        self.R = np.eye(2)*.08**2

    def update(self, t, point, pose_ok=True):
        if self.state == 'HOLD':
            return
        if not pose_ok or not math.isfinite(t) or (self.time is not None and
                not 0 < t-self.time <= .5):
            self.state = 'HOLD'
            return
        if point is not None and not np.isfinite(point).all():
            point = None
        if self.x is None:
            if point is not None:
                self.x = np.r_[point, 0., 0.]
                self.P = np.diag([.0064, .0064, 1., 1.])
                self.last = self.time = t
                self.hits = 1
                self.anchor = self.x[:2].copy()
            return
        dt = t-self.time
        self.time = t
        F = np.eye(4)
        F[:2, 2:] = np.eye(2)*dt
        G = np.vstack((np.eye(2)*dt**2/2, np.eye(2)*dt))
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + 1.8**2 * G @ G.T
        age = t-self.last
        if age > 3:
            self.state = 'HOLD'
            return
        S = self.P[:2,:2] + self.R
        accepted = False
        if point is not None:
            residual = point-self.x[:2]
            accepted = norm(residual) < 1.2 and residual @ np.linalg.solve(S,residual) < 9.21
        if not accepted:
            self.hits = 0
            if self.state == 'WAIT':
                self.x = self.last = self.anchor = None
                return
            self.state = 'PREDICT' if age < .35 else 'SEARCH'
            return
        self.hits += 1
        if self.state in ('SEARCH','REACQUIRE'):
            self.state = 'REACQUIRE'
            if self.hits < 3:
                return
        K = np.linalg.solve(S, self.P[:2,:]).T
        self.x += K @ residual
        A = np.eye(4)
        A[:,:2] -= K
        self.P = A @ self.P @ A.T + K @ self.R @ K.T
        self.last = t
        self.anchor = self.x[:2].copy()
        if self.hits >= 3 or self.state != 'WAIT':
            self.state = 'TRACK'


def clear(a, b, blocks, margin=0.):
    """Segment vs closed, expanded axis-aligned rectangles."""
    for x,y,u,v in blocks:
        start, end = 0., 1.
        for i, (lo,hi) in enumerate(((x-margin,u+margin),(y-margin,v+margin))):
            d = b[i]-a[i]
            if abs(d)<1e-9:
                if not lo <= a[i] <= hi:
                    break
            else:
                t1,t2 = (lo-a[i])/d,(hi-a[i])/d
                start,end = max(start,min(t1,t2)),min(end,max(t1,t2))
            if start>end:
                break
        else:
            return False
    return True


def plan(p, track, blocks, distance=2.2):
    """Find a reachable observation point via a small visibility graph."""
    if not math.isfinite(distance) or distance <= 0:
        raise ValueError("Expected positive stand-off distance")
    if track.state not in ('SEARCH','TRACK'):
        return []
    center = track.x[:2].copy()
    if track.state == 'SEARCH':
        drift = center-track.anchor
        center = track.anchor + drift/max(1.,norm(drift)/.9)
    nodes = [p]
    for x,y,u,v in blocks:
        nodes.extend(np.array([a,b]) for a in (x-.48,u+.48) for b in (y-.48,v+.48))
    costs = [0.] + [math.inf]*(len(nodes)-1)
    paths = [[] for _ in nodes]
    todo = set(range(len(nodes)))
    while todo:
        i = min(todo,key=costs.__getitem__)
        todo.remove(i)
        if not math.isfinite(costs[i]):
            break
        for j in todo:
            cost = costs[i]+norm(nodes[i]-nodes[j])
            if cost < costs[j] and clear(nodes[i],nodes[j],blocks,.4):
                costs[j],paths[j] = cost,paths[i]+[nodes[j]]
    best,route = math.inf,[]
    for a in np.arange(48)*math.tau/48:
        goal = center + distance*np.array([math.cos(a),math.sin(a)])
        if not clear(goal,center,blocks) or (track.state == "SEARCH" and not clear(goal,track.x[:2],blocks,.2)):
            continue
        for i,n in enumerate(nodes):
            cost = costs[i]+norm(n-goal)
            if cost < best and clear(n,goal,blocks,.4):
                best,route = cost,paths[i]+[goal]
    return route
