"""NumPy + LAP adapters for axis-aligned Ultralytics ByteTrack, without torch."""
import numpy as np
import lap


def xywh2ltwh(box):
    out = box.copy()
    out[:2] -= box[2:4] * .5
    return out


def iou_distance(tracks, detections):
    a = np.asarray([t.xyxy for t in tracks], dtype=np.float32).reshape(-1, 1, 4)
    b = np.asarray([t.xyxy for t in detections], dtype=np.float32).reshape(1, -1, 4)
    wh = np.minimum(a[...,2:], b[...,2:]) - np.maximum(a[...,:2], b[...,:2])
    inter = np.maximum(wh, 0).prod(-1)
    union = sum(np.maximum(x[...,2:] - x[...,:2], 0).prod(-1) for x in (a,b)) - inter
    return 1 - inter / np.maximum(union, 1e-7)


def fuse_score(cost, detections):
    return 1 - (1 - cost) * np.asarray([d.score for d in detections])


def linear_assignment(cost, thresh):
    if not cost.size:
        return [], list(range(cost.shape[0])), list(range(cost.shape[1]))
    _, a, b = lap.lapjv(cost, extend_cost=True, cost_limit=thresh)
    return [(i,j) for i,j in enumerate(a) if j >= 0], np.flatnonzero(a<0), np.flatnonzero(b<0)
