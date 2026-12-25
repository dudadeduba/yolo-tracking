"""Compare associations using identical cached RGB detector outputs."""
import json
from pathlib import Path
from pc_meter import DesktopMeter,Detection
from depth_estimator import DepthConfig

def compare(path):
    rows=json.loads(path.read_text())
    tracker=DesktopMeter(DepthConfig())
    first=next(r['ids'][0] for r in rows if r['ids'])
    before=after=seen=locked=old=0
    ids=set()
    events=[]
    for r in rows:
        raw=[Detection((x,y,x+w,y+h),s,None) for s,(x,y,w,h) in r['boxes']]
        ds=tracker.associate(raw,(720,1280))
        visible=[d.track_id for d in ds if d.track_id is not None]
        ids.update(visible)
        prev=tracker.lock.locked_id
        key=tracker.select(ds,r['seconds'])
        if key and prev!=key:
            events.append((round(r['seconds'],2),key))
        before+=len(r['ids'])>1
        after+=len(visible)>1
        seen+=bool(visible)
        old+=first in r['ids']
        locked+=key is not None
    return dict(frames=len(rows),multi_before=before,multi_after=after,
                seen_before=sum(bool(r['ids']) for r in rows),seen_after=seen,
                original_id_visible=old,geometric_lock=locked,unique_after=len(ids),events=events)

if __name__=='__main__':
    folder=Path(__file__).resolve().parents[1]/'deploy/build_v2/audit'
    stats={p.stem:compare(p) for p in sorted(folder.glob('video*.json'))}
    print(stats)
    (folder/'desktop_results.json').write_text(json.dumps(stats,indent=2))
