"""Local closed-loop ROS 2 test with course EGO, simulated sensors and vehicle."""
import argparse
import json
import math
import os
import signal
import subprocess
import time

import numpy as np
from numpy.linalg import norm
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from traj_utils.msg import Bspline

from run import ROOT, BLOCKS, DISTANCE, DT, limit, sense, metrics
from tracking import Track, clear, plan
from render_ego import render

FRAME = 'vins_world'


def wall_cloud():
    # Known stationary walls extend from the ground to the virtual ceiling.
    points = []
    for x, y, u, v in BLOCKS:
        for a in np.arange(x, u+.001, .1):
            for b in np.arange(y, v+.001, .1):
                for z in np.arange(.05, 2.51, .15):
                    points.append((a, b, z))
    return create_cloud_xyz32(Header(frame_id=FRAME), points)


class Bridge:
    def __init__(self):
        self.node = rclpy.create_node('offline_follow_sim')
        self.odom = self.node.create_publisher(Odometry, '/ego/odometry', 10)
        self.cloud = self.node.create_publisher(PointCloud2, '/ego/depth_cloud_world', 5)
        self.goal = self.node.create_publisher(PoseStamped, '/goal_pose', 5)
        self.node.create_subscription(PositionCommand, '/drone_0_planning/pos_cmd',
                                      self.receive, 10)
        self.node.create_subscription(Bspline, '/drone_0_planning/bspline', self.spline, 10)
        self.node.create_subscription(PointCloud2, '/drone_0_grid/grid_map/occupancy_inflate',
                                      self.grid, 2)
        self.cloud_msg = wall_cloud()
        self.cmd = None
        self.commands = self.splines = self.cells = 0
        self.controls = []
        self.sent = []
        self.min_id = 0

    def grid(self, msg):
        self.cells = msg.width * msg.height

    def spline(self, msg):
        self.splines += 1
        self.controls = [[p.x, p.y] for p in msg.pos_pts]

    def receive(self, msg):
        self.commands += 1
        self.cmd = msg

    def stamp(self):
        return self.node.get_clock().now().to_msg()

    def feed(self, p, v, yaw, cloud):
        odom = Odometry()
        odom.header = Header(frame_id=FRAME, stamp=self.stamp())
        odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = map(float, p)
        odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.linear.z = map(float, v)
        odom.pose.pose.orientation.z = math.sin(yaw/2)
        odom.pose.pose.orientation.w = math.cos(yaw/2)
        self.odom.publish(odom)
        if cloud:
            self.cloud_msg.header.stamp = odom.header.stamp
            self.cloud.publish(self.cloud_msg)

    def send(self, t, xy):
        goal = PoseStamped()
        goal.header = Header(frame_id=FRAME, stamp=self.stamp())
        goal.pose.position.x, goal.pose.position.y = map(float, xy)
        goal.pose.position.z = 1.
        goal.pose.orientation.w = 1.
        self.min_id = self.cmd.trajectory_id if self.cmd else 0
        self.goal.publish(goal)
        self.sent.append([t, *xy])
        print('goal', round(t, 2), np.round(xy, 2))

    def spin_until(self, deadline):
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=max(0., deadline-time.monotonic()))

    def setpoint(self):
        cmd = self.cmd
        if cmd is None or cmd.trajectory_id <= self.min_id:
            return None
        age = (self.node.get_clock().now().nanoseconds -
               cmd.header.stamp.sec*10**9 - cmd.header.stamp.nanosec)*1e-9
        if not 0 <= age < .25 or cmd.header.frame_id != FRAME:
            return None
        pos, vel = cmd.position, cmd.velocity
        return np.array([pos.x, pos.y, pos.z]), np.array([vel.x, vel.y, vel.z])


def simulate(io, scenario, seconds):
    fixed = scenario == 'wall'
    pace = .13 if scenario == 'slow' else .245
    p = np.array([2.2, .65, 1.]) if fixed else np.array([2.6, 1.9, 1.])
    v = np.zeros(3)
    yaw = 0.
    rng = np.random.default_rng(42)
    track = Track()
    for i in range(200):
        io.feed(p, v, yaw, i % 4 == 0)
        io.spin_until(time.monotonic()+DT)
        if io.goal.get_subscription_count() and io.cells:
            break
    else:
        raise RuntimeError('No EGO goal subscriber or inflated map. Check planner log.')
    print('Inflated map points:', io.cells)
    rows = []
    active = None
    start = time.monotonic()
    for k in range(int(seconds/DT)+1):
        t = time.monotonic()-start
        if fixed:
            target = np.array([6.1, .35])
            visible, obs = clear(p[:2], target, BLOCKS), None
            state, estimate, goal = 'FIXED', None, target
        else:
            target = np.array([5.4 + .16*max(0, t-3.4/pace), max(-1.45, 1.95-pace*t)])
            visible, obs = sense(p[:2], yaw, target, rng.normal(0, .08, 2))
            track.update(t, obs)
            state = track.state
            estimate = track.x[:2] if track.x is not None and state != 'HOLD' else None
            # Use only the observation destination. EGO alone supplies motion.
            if k % 4 == 0 or rows[-1]['state'] != state:
                candidates = plan(p[:2], track, BLOCKS, DISTANCE)
                goal = candidates[-1] if candidates else None
        if not rows or rows[-1]['state'] != state:
            print('state', round(t, 2), state)
        if not fixed and active is not None and norm(active-p[:2]) < .2:
            active = None
        if goal is None:
            active = None
            io.min_id = io.cmd.trajectory_id if io.cmd else 0
        elif (not io.sent or t-io.sent[-1][0] >= 1.) and norm(goal-p[:2]) > .26:
            if active is None or norm(goal-active) > .2:
                io.send(t, goal)
                active = goal
        ref = io.setpoint() if active is not None else None
        desired = np.zeros(3)
        if ref is not None:
            pos, vel = ref
            desired = limit(vel + 2*(pos-p), .4)
        next_v = v + limit(desired-v, .5*DT)
        next_p = p + next_v*DT
        guard = not clear(p[:2], next_p[:2], BLOCKS, .2) or not .2 < next_p[2] < 2.5
        if guard:
            next_v, next_p = np.zeros(3), p
        rows.append(dict(t=t, p=p[:2], v=v[:2], z=p[2], yaw=yaw, target=target,
                         obs=obs, est=estimate, state=state, visible=visible, pose=True,
                         path=[] if active is None else [active], anchor=track.anchor,
                         dist=norm(target-p[:2]), guard=guard,
                         ref=None if ref is None else ref[0], controls=io.controls if ref else [],
                         trajectory=io.cmd.trajectory_id if io.cmd else None))
        if estimate is not None:
            dx, dy = estimate-p[:2]
            yaw += np.clip(math.remainder(math.atan2(dy,dx)-yaw, math.tau), -DT, DT)
        v, p = next_v, next_p
        io.feed(p, v, yaw, k % 4 == 0)
        io.spin_until(start+(k+1)*DT)
    return rows


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('scenario', choices=['wall','follow','slow'], default='follow', nargs='?')
    parser.add_argument('--seconds', type=int, default=38)
    args = parser.parse_args()
    if not 1 <= args.seconds <= 120:
        parser.error('Choose a duration from 1 to 120 seconds')
    if os.getpid()!=1 or os.getenv('ROS_DOMAIN_ID')!='91':
        raise RuntimeError('Use bash run_ego.sh to start in an isolated namespace')
    rclpy.init()
    io = Bridge()
    log = ROOT/'.ego'/f'{args.scenario}.log'
    with log.open('w') as output:
        proc = subprocess.Popen(['ros2','launch','ego_planner','real_run.launch.py'],
                                stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            rows = simulate(io, args.scenario, args.seconds)
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(4)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
            io.node.destroy_node()
            rclpy.shutdown()
    output_log = log.read_text(errors='replace')
    if 'process has died' in output_log or proc.returncode != 0:
        raise RuntimeError('EGO node or launch failure. Inspect '+str(log))
    stats = metrics(rows)
    stats.update(goals=len(io.sent), splines=io.splines, commands=io.commands,
                 used=sum(r['ref'] is not None for r in rows))
    stats['min_wall_m'] = round(min(norm(np.maximum(0, np.maximum(
        np.array([a,b])-row['p'], row['p']-[c,d]))) for row in rows for a,b,c,d in BLOCKS),3)
    print(json.dumps(stats))
    result = dict(rows=rows, stats=stats, goals=io.sent)
    (ROOT/'.ego'/f'{args.scenario}.json').write_text(json.dumps(result,default=lambda x:x.tolist()))
    render()
    if not stats['used'] or not io.splines or stats['guard_count']:
        raise RuntimeError('Planner test failed. Inspect '+str(log))


if __name__ == '__main__':
    main()
