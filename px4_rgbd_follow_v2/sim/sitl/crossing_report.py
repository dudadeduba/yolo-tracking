"""Evaluate PX4 estimates relative to commanded Gazebo obstacle poses."""
import json
from pathlib import Path
import numpy as np

HERE=Path(__file__).resolve().parent


def assess(result, case):
    rows=[r for r in result['rows'] if 'state' in r]
    p=np.array([r['p'][:2] for r in rows])
    box=np.array([r['box'] for r in rows])
    target=np.array([r['target'] for r in rows])
    clearance=np.linalg.norm(np.maximum(0,abs(p-box)-[.3,.35]),axis=1)
    angle=np.arctan2(*(target-p).T[::-1])-np.array([r['yaw'] for r in rows])
    error=np.degrees(np.abs(np.arctan2(np.sin(angle),np.cos(angle))))
    states=[r['state'] for r in rows]
    assert min(clearance)>.35 and any(r['active'] for r in rows)
    assert np.ptp(box[:,1])>3 and np.ptp(target[:,1])>1
    assert any(not r['visible'] for r in rows)
    hold_drift=None
    if case in ('dynamic','late_repeat'):
        k=states.index('SEARCH')
        j=states.index('REACQUIRE',k)
        assert any(r['active'] and r['state']=='TRACK' for r in rows[j:])
        assert np.linalg.norm(target[-1]-p[-1])<2.6 and p[-1,0]>box[-1,0]
        assert np.percentile(error,95)<15 and len(result['goals'])>=2
    else:
        assert 'PLANNER_REJECTED' in states, 'Late crossing did not exercise the rejection branch. Inspect result.json.'
        k=states.index('PLANNER_REJECTED')
        assert all(not r['active'] for r in rows[k:])
        hold_drift=float(np.max(np.linalg.norm(p[k:]-p[k],axis=1)))
        assert hold_drift<.5
    return dict(min_center_gap_m=round(float(min(clearance)),3),
                yaw_error_p95_deg=round(float(np.percentile(error,95)),2),
                end_range_m=round(float(np.linalg.norm(target[-1]-p[-1])),2),
                after_reject_m=None if hold_drift is None else round(hold_drift,3),
                goals=len(result['goals']),splines=result['splines'])


if __name__=='__main__':
    data={}
    for case in ['dynamic','late','late_repeat']:
        if case=='late_repeat' and not (HERE/'late_repeat.json').exists():
            continue
        run=json.loads((HERE/(case+'.json')).read_text())
        stats=assess(run,case)
        print(case,stats)
        data[case]=dict(stats=stats,rows=[[round(r['t'],2),*map(lambda a:round(a,4),
            [*r['p'][:2],*r['box'],*r['target'],r['yaw']]),r['state'],r['active'],r['visible']]
            for r in run['rows'] if 'state' in r])
    page=(HERE/'crossing_template.html').read_text().replace('__DATA__',json.dumps(data))
    (HERE/'crossing.html').write_text(page)
