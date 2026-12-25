"""Shared RGB-D association for desktop and board. Coordinates are xyxy in source pixels."""
from types import SimpleNamespace
import math
import numpy as np
from target_tracker import Detection, TargetTracker, overlap
from depth_estimator import DepthEstimator


def area(b):
    return (b[2]-b[0])*(b[3]-b[1])


def suppress(boxes, high=.35):
    # Prefer a credible complete box over a high scoring fragment.
    def rank(d):
        return (d.confidence >= high, d.confidence * math.sqrt(area(d.box)))
    keep = []
    for d in sorted(boxes, key=rank, reverse=True):
        if all(overlap(d.box,k.box)<.5 for k in keep):
            keep.append(d)
    return keep


def nearby(a,b):
    if not .3 <= area(a)/area(b) <= 3.33:
        return False
    return all(abs(a[i]+a[i+2]-b[i]-b[i+2]) <=
               1.25*max(a[i+2]-a[i],b[i+2]-b[i]) for i in (0,1))


class Boxes:
    def __init__(self, data, shape):
        self.data = data
        self.xywh = data[:, :4].copy()
        self.xywh[:,2:4] -= self.xywh[:,:2]
        self.xywh[:,:2] += self.xywh[:,2:4]/2
        self.conf = data[:, 4]
        self.cls = np.zeros(len(data), dtype=np.float32)

    def __len__(self):
        return len(self.data)

    def __getitem__(self, key):
        return Boxes(self.data[key],None)


class MeterBase:
    def __init__(self, config, tilt=0, high=.35):
        self.high = high
        self.low = min(.10,high/2)
        self.byte = self.tracker_type(SimpleNamespace(track_buffer=30,match_thresh=.8,
            track_high_thresh=high,track_low_thresh=self.low,new_track_thresh=high,fuse_score=True))
        self.lock = TargetTracker(config,tilt)
        self.reset()

    def reset(self):
        self.byte.reset()
        self.lock.reset()
        self.last = self.pending = self.last_depth = None
        self.last_t = self.last_depth_t = -math.inf
        self.count = self.relinks = 0
        self.blocked = False
        self.velocity = (0.,0.)
        self.previous = []
        self.distractors = set()

    def associate_raw(self, raw, shape):
        # Two established tracks converging must not be silently merged.
        if self.lock.locked_id is not None and len(self.previous)>1:
            for d in raw:
                if sum(nearby(d.box,x.box) for x in self.previous)>1:
                    self.blocked = True
        kept = suppress(raw,self.high)
        arr = np.array([[*d.box,d.confidence,0] for d in kept],dtype=np.float32).reshape(-1,6)
        rows = self.byte.update(Boxes(arr, shape))
        ids = {int(row[-1]):int(row[4]) for row in rows}
        ds = [Detection(d.box,d.confidence,ids.get(i)) for i,d in enumerate(kept)
              if i in ids or d.confidence>=self.high]
        self.previous = [d for d in ds if d.track_id is not None]
        return ds

    def select(self, ds, t, depth=None, scale=None):
        """Return a confirmed raw ID. RGB replay can only evaluate the geometric gates."""
        key = self.lock.locked_id
        if key is not None:
            if not 0 < t-self.last_t <= .8:
                self.blocked = True
            if self.blocked:
                self.lock.ambiguous = True
                return None
            current = next((d for d in ds if d.track_id==key),None)
            if current is not None:
                self.distractors.update(d.track_id for d in ds if d.track_id not in (None,key))
                dt = t-self.last_t
                self.velocity = tuple(((current.box[j]+current.box[j+2])-
                                       (self.last[j]+self.last[j+2]))/(2*dt)
                                      for j in (0,1)) if dt<=.1 else (0.,0.)
                self.last,self.last_t = current.box,t
                self.pending = None
                return key
        options = [d for d in ds if d.track_id is not None and d.confidence>=self.high]
        if key is None:
            d = next((x for x in options if x.track_id==self.pending),None)
            d = d or max(options,key=lambda x:x.confidence,default=None)
        else:
            d = options[0] if len(options)==len(ds)==1 else None
            anchor = self.pending_box if d and d.track_id==self.pending else self.last
            close = d and nearby(anchor,d.box)
            # A fast pan can cause a few missed frames. Bound extrapolation
            # in time and in multiples of the last observed object size.
            dt = t-self.last_t
            if d and not close and self.pending is None and dt<=.21:
                # Allow acceleration along the observed direction only.
                for factor in (1., 1.5, 2.):
                    offset = [max(-3*size,min(3*size,v*dt*factor)) for size,v in
                              zip((anchor[2]-anchor[0],anchor[3]-anchor[1]),self.velocity)]
                    predicted = tuple(x+offset[j%2] for j,x in enumerate(anchor))
                    close = close or nearby(predicted,d.box)
            if d and (d.track_id in self.distractors or not close):
                d = None
            if d and depth is not None:
                sample = DepthEstimator(self.lock.estimator.cfg).update(depth,d.box,scale,t)
                if (sample is None or self.last_depth is None or t-self.last_depth_t>.8
                        or abs(sample.raw_m-self.last_depth)>self.lock.estimator.cfg.max_jump_m):
                    d = None
        if d is None:
            self.pending = None
            return None
        self.count = self.count+1 if d.track_id==self.pending else 1
        self.pending_box = d.box
        self.pending = d.track_id
        if self.count<3:
            return None
        if key is not None:
            self.relinks += 1
            self.lock.estimator.reset()
        self.velocity = (0.,0.)
        self.distractors.update(x.track_id for x in ds if x.track_id not in (None,d.track_id))
        self.lock.locked_id = d.track_id
        self.pending = None
        self.last,self.last_t = d.box,t
        return d.track_id

    def update(self, raw, depth, scale, intr, t):
        ds = self.associate(raw,depth.shape)
        key = self.select(ds,t,depth,scale)
        est = self.lock.update(ds if key is not None else [],depth,scale,intr,t)
        if est.depth is not None:
            self.last_depth,self.last_depth_t = est.depth.raw_m,t
        return ds,est
