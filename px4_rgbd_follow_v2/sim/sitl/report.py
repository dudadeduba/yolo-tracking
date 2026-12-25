"""Cross-check the latest passing captures against PX4's onboard logs."""
import json
from pathlib import Path

import numpy as np
from pyulog import ULog

HERE = Path(__file__).resolve().parent


def read(case):
    raw = (HERE / (case+'.json')).read_bytes()
    result = json.loads(raw)
    root = next(p.parent for p in (HERE.parent/'.ego').glob('sitl-*/result.json')
                if p.read_bytes() == raw)
    log = ULog(str(next(root.glob('log/*/*.ulg'))))
    def topic(name):
        return log.get_dataset(name).data
    status = topic('vehicle_status')
    sw = topic('manual_control_switches')
    sticks = topic('manual_control_setpoint')
    pos = topic('vehicle_local_position_groundtruth')
    def states(times):
        return status['nav_state'][np.searchsorted(status['timestamp'], times, 'right')-1]
    off = status['timestamp'][status['nav_state']==14][0]
    end = status['timestamp'][(status['timestamp']>off) & (status['nav_state']!=14)][0]
    assert np.all(status['nav_state'][status['timestamp']>=end]==2)
    assert bool(status['failsafe'][status['timestamp']>=end][0]) == (case=='loss')
    if case != 'takeoff':
        pushed = sticks['timestamp'][sticks['roll']>.45]
        assert len(pushed) and np.all(states(pushed)==14)
    delay = None
    if case != 'loss':
        event = sw['timestamp'][(sw['timestamp']>off) & (sw['mode_slot']==4)][0]
        delay = (int(end)-int(event))/1000
        assert 0<=delay<500
    ts = pos['timestamp']
    xyz = np.column_stack((pos['y']+2.2, pos['x']+.65, -pos['z']))
    after = xyz[ts>=end]
    travel = np.linalg.norm(after[:,:2]-after[0,:2],axis=1).max()
    blocks = result.get('blocks', [[3.5,-1,4.6,1.1],[7.5,1,8.6,2.5]])
    gap = min(np.linalg.norm(xyz[:,:2]-np.clip(xyz[:,:2],b[:2],b[2:]),axis=1).min()
              for b in blocks)
    error = np.linalg.norm(xyz[-1,:2]-[6.1,.35])
    print(case,root.name,'switch ms',delay,'excursion m',round(float(travel),3),
          'min gap m',round(float(gap),3),'goal error m',round(float(error),3),
          'min altitude after m',round(float(after[:,2].min()),3))
    if travel>.5 or gap<.4 or after[:,2].min()<.2 or (case=='wall' and error>.3):
        raise ValueError('Trajectory outside simulation regression limits')
    idx = np.unique(np.r_[np.arange(0,len(ts),5),np.searchsorted(ts,end),len(ts)-1])
    data = np.column_stack(((ts.astype(float)-float(end))/1e6,xyz,states(ts)))[idx]
    return dict(path=data.round(3).tolist(), blocks=blocks, delay=delay,
                travel=round(float(travel),3), gap=round(float(gap),3))


if __name__ == '__main__':
    runs = {key:read(key) for key in ['switch','takeoff','loss','wall']}
    page = (HERE/'template.html').read_text().replace('__RUNS__',json.dumps(runs))
    (HERE/'replay.html').write_text(page)
