"""Geometry and goal selection, independent of ROS and flight control."""
import math
import numpy as np
if __package__:
    from .sim.tracking import Track
else:
    try:
        from sim.tracking import Track
    except ModuleNotFoundError:
        from tracking import Track  # flat Host_2 deployment


def transform_point(point, translation, xyzw):
    """Apply T_world_color_optical to the measured (right, down, forward) point."""
    q = np.asarray(xyzw, float)
    p = np.asarray(point, float)
    if not np.isfinite([*p, *q, *translation]).all() or not .99 < np.linalg.norm(q) < 1.01:
        raise ValueError('Invalid point or transform')
    q = q / np.linalg.norm(q)
    uv = np.cross(q[:3], p)
    return p + 2*(q[3]*uv + np.cross(q[:3], uv)) + translation


def observation_goal(body, center, cloud, distance=2.2, height=1.):
    """Rank observation positions. Route feasibility is handled by EGO."""
    if not np.isfinite(distance) or distance<=0:
        raise ValueError('Invalid distance')
    vector = body[:2]-center[:2]
    if np.linalg.norm(vector)<.1:
        return None
    initial = math.atan2(vector[1], vector[0])
    angles = initial + np.arange(48)*math.tau/48
    ring = center[:2] + distance*np.stack([np.cos(angles), np.sin(angles)], axis=1)
    # Reject occupied destinations, and exclude the object itself from sight tests.
    nearby = cloud[np.sum((cloud[:,:2]-center[:2])**2,axis=1)<(distance+.55)**2]
    for idx in np.argsort(np.linalg.norm(ring-body[:2],axis=1)):
        goal = np.r_[ring[idx], height]
        delta = nearby-goal
        if np.any(np.sum(delta**2,axis=1)<.45**2):
            continue
        ray = center-goal
        u = np.sum(delta*ray,axis=1)/np.dot(ray,ray)
        between = (u>0) & (u<1-.25/distance)
        if np.any(np.sum((delta[between]-u[between,None]*ray)**2,axis=1)<.12**2):
            continue
        return goal
    return None


class FollowWorld:
    def __init__(self, distance=2.2):
        self.track = Track()
        self.distance = distance
        self.z = None
        self.sent = None
        self.sent_at = -math.inf
        self.mode = None

    def observe(self, t, world):
        self.track.update(t, None if world is None else world[:2])
        if self.track.last == t and world is not None:
            self.z = world[2]

    def center(self):
        tr = self.track
        if tr.state not in ('TRACK','SEARCH'):
            return None
        xy = tr.x[:2].copy()
        if tr.state=='SEARCH':
            move = xy-tr.anchor
            xy = tr.anchor + move/max(1.,np.linalg.norm(move)/.9)
        return np.r_[xy,self.z]

    def should_send(self, t, goal):
        if t-self.sent_at < 1.:
            return False
        if self.sent is not None and self.mode==self.track.state and np.linalg.norm(goal-self.sent)<.25:
            return False
        self.sent_at, self.sent, self.mode = t, goal.copy(), self.track.state
        return True
