"""Single identity lock and aligned RGB-D geometry shared by demo and bench."""
from dataclasses import dataclass
import math
from typing import Optional

from depth_estimator import DepthConfig, DepthEstimator, DepthResult
from follow_core import Observation


@dataclass(frozen=True)
class Detection:
    box: tuple
    confidence: float
    track_id: Optional[int]


@dataclass(frozen=True)
class Estimate:
    locked_id: Optional[int]
    reason: str
    target: Optional[Detection] = None
    depth: Optional[DepthResult] = None
    frd: Optional[tuple] = None
    observation: Optional[Observation] = None


def detect(model, image, target_class, conf):
    result = model.track(image, persist=True, tracker="bytetrack.yaml",
                         classes=[target_class], conf=conf, verbose=False)[0]
    boxes = result.boxes
    if boxes is None:
        return []
    # Ultralytics can return raw detections before any track is confirmed.
    return [Detection(tuple(row[:4]), row[-2], int(row[4]) if boxes.is_track else None)
            for row in boxes.data.cpu().tolist()]


def position(box, z, intr, tilt):
    """Pinhole approximation, origin at camera, fixed downward tilt in radians."""
    x1, y1, x2, y2 = box
    right = ((x1+x2)/2 - intr.ppx) * z / intr.fx
    y = ((y1+y2)/2 - intr.ppy) * z / intr.fy
    c, s = math.cos(tilt), math.sin(tilt)
    return z*c - y*s, right, z*s + y*c


def overlap(a, b):
    def area(box):
        return (box[2]-box[0]) * (box[3]-box[1])
    intersection = math.prod(max(0, min(a[i+2], b[i+2]) - max(a[i], b[i]))
                             for i in (0, 1))
    return intersection / max(1, min(area(a), area(b)))


class TargetTracker:
    def __init__(self, config: DepthConfig, camera_down_deg=0):
        self.estimator = DepthEstimator(config)
        self.tilt = math.radians(camera_down_deg)
        self.locked_id = None
        self.ambiguous = False

    def reset(self):
        self.locked_id = None
        self.ambiguous = False
        self.estimator.reset()

    def update(self, detections, depth, scale, intr, timestamp):
        est = self.estimator
        if self.locked_id is None:
            first = max((d for d in detections if d.track_id is not None),
                        key=lambda d: d.confidence, default=None)
            if first is not None:
                self.locked_id = first.track_id
        key = self.locked_id
        target = next((d for d in detections if key is not None and d.track_id == key), None)
        if target and any(overlap(target.box, d.box) >= 0.5
                          for d in detections if d is not target):
            # Similar objects crossing can swap IDs even with a motion tracker.
            self.ambiguous = True
        if self.ambiguous or target is None:
            est.mark_missing(timestamp)
            reason = "AMBIGUOUS_RESET" if self.ambiguous else (
                "WAITING" if key is None else "LOCK_LOST")
            return Estimate(key, reason)

        m = est.update(depth, target.box, scale, timestamp)
        if m is None:
            return Estimate(key, est.last_reason, target)
        frd = position(target.box, m.filtered_m, intr, self.tilt)
        f, r, _ = frd
        raw_f = position(target.box, m.raw_m, intr, self.tilt)[0]
        if not 0 < f <= est.cfg.max_m:
            return Estimate(key, "BAD_GEOMETRY", target, m, frd)
        if m.consecutive < est.cfg.warmup_frames:
            return Estimate(key, "WARMUP", target, m, frd)
        # Do not let EMA lag hide a closer surface on approach.
        obs = Observation(timestamp, math.atan2(r, f), min(f, raw_f), target.confidence)
        return Estimate(key, "OK", target, m, frd, obs)
