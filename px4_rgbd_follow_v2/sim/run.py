"""Run the offline benchmark and build a self-contained browser replay."""
import argparse
import json
import math
from pathlib import Path

import numpy as np
from numpy.linalg import norm

from tracking import Track, plan, world_point, clear

ROOT = Path(__file__).resolve().parent
DT = .05
BLOCKS = [[3.5, -1, 4.6, 1.1], [7.5, 1, 8.6, 2.5]]
CASES = ('normal', 'loss', 'outlier', 'pose')
DISTANCE = 2.2


def limit(v, cap):
    return v / max(1, norm(v) / cap)


def sense(p, yaw, target, noise):
    # The simulated sensor alone tests the true line of sight and camera FOV.
    visible = clear(p, target, BLOCKS)
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = target - p
    forward, right = c*dx + s*dy, s*dx - c*dy
    if not visible or abs(math.atan2(right, forward)) >= .65:
        return visible, None
    obs = world_point(p, yaw, forward + noise[0], right + noise[1])
    return visible, obs


def simulate(case, seed=42):
    if case not in CASES:
        raise ValueError(case)
    rng = np.random.default_rng(seed)
    track = Track()
    p, v = np.array([1., 2.]), np.zeros(2)
    yaw = -.45
    route, rows = [], []
    for k in range(361):
        t = k * DT
        target = np.array([5.4 + max(t-10, 0)*.38, max(-2.4, 2.1-.47*t)])
        visible, obs = sense(p, yaw, target, rng.normal(0, .08, 2))
        pose_ok = not (case == 'pose' and 6 <= t < 7)
        if (case == 'loss' and t >= 5) or not pose_ok:
            obs = None
        if case == 'outlier' and 12 <= t < 12.25:
            obs = target + [3, 2]

        old = track.state
        track.update(t, obs, pose_ok)
        if k % 4 == 0 or old != track.state:
            route = plan(p, track, BLOCKS, DISTANCE)
        if route and not clear(p, route[0], BLOCKS, .4):
            route = []
        desired = limit(2*(route[0]-p), .95) if route else np.zeros(2)
        estimate = track.x[:2].copy() if track.x is not None and track.state != 'HOLD' else None
        next_yaw = yaw
        if estimate is not None:
            dx, dy = estimate - p
            error = math.remainder(math.atan2(dy, dx)-yaw, math.tau)
            next_yaw += np.clip(error, -DT, DT)

        next_v = v + limit(desired-v, 1.5*DT)
        # Independent simulation guard. Record interventions instead of hiding them.
        guard = not clear(p, p + next_v*DT, BLOCKS, .35)
        if guard:
            next_v = np.zeros(2)
        rows.append(dict(t=t, p=p, v=v, yaw=yaw, target=target, obs=obs, est=estimate,
                         state=track.state, visible=visible, path=route, dist=norm(target-p),
                         anchor=track.anchor, guard=guard, pose=pose_ok))
        v, p, yaw = next_v, p + next_v*DT, next_yaw
    return rows


def metrics(rows):
    # Compare measurements and estimates on exactly the same time samples.
    common = [r for r in rows if r['obs'] is not None and r['est'] is not None]
    def rmse(key):
        if not common:
            return None
        return round(math.sqrt(np.mean([norm(r[key]-r['target'])**2 for r in common])), 3)

    gaps = [r for r in rows if not r['visible'] and r['est'] is not None]
    return dict(blocked_s=round(DT*sum(not r['visible'] for r in rows[:-1]), 2),
                raw_rmse_m=rmse('obs'), filtered_rmse_m=rmse('est'),
                max_hidden_error_m=round(max((norm(r['est']-r['target']) for r in gaps), default=0), 3),
                guard_count=sum(r['guard'] for r in rows), final=rows[-1]['state'],
                final_distance_m=round(rows[-1]['dist'], 2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed', type=int, default=42)
    args = parser.parse_args()
    data = dict(blocks=BLOCKS, dt=DT, distance=DISTANCE, seed=args.seed, stats={})
    for case in CASES:
        rows = data[case] = simulate(case, args.seed)
        data['stats'][case] = metrics(rows)
        print(case, json.dumps(data['stats'][case]))
    payload = json.dumps(data, default=lambda x: x.tolist(), allow_nan=False, separators=(',', ':'))
    template = (ROOT/'view.html').read_text()
    if template.count('/*DATA*/') != 1:
        raise ValueError('Missing replay data slot')
    (ROOT/'replay.html').write_text(template.replace('/*DATA*/', payload))


if __name__ == '__main__':
    main()
