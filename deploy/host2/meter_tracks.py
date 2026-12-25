"""Adapter for NPU xywh boxes and aligned Z16 images."""
from types import SimpleNamespace
from bytetrack.byte_tracker import BYTETracker
from meter_core import MeterBase, Detection
from depth_estimator import DepthConfig


class MeterTracks(MeterBase):
    tracker_type = BYTETracker

    def __init__(self):
        super().__init__(DepthConfig())

    def associate(self, boxes, shape=None):
        raw = [Detection((x,y,x+w,y+h),float(score),None)
               for score,(x,y,w,h) in boxes]
        return self.associate_raw(raw,shape)

    def update(self, boxes, depth, stamp, k):
        intr = SimpleNamespace(fx=k[0],fy=k[4],ppx=k[2],ppy=k[5])
        return super().update(boxes,depth,.001,intr,stamp)[1]
