"""Verify original ID selection, second-stage association, loss and depth."""
import numpy as np
from meter_tracks import MeterTracks


def check():
    tracker = MeterTracks()
    depth = np.full((480,640), 2000, np.uint16)
    depth[:,400:] = 3500
    k = [520,0,320,0,520,240]
    other = (.99, [420,120,80,100])
    target = (.9, [120,120,80,100])
    for i, boxes in enumerate([[target]]*5 + [[target,other], [other,target],
                               [other,(.22,target[1])], [other], [other,target]]):
        r = tracker.update(boxes,depth,1+i/30,k)
        if i==2:
            key = r.locked_id
            assert key is not None
        if i<2:
            assert r.locked_id is None
            continue
        assert r.locked_id==key
        if i in (6,7):
            assert r.reason=='OK' and r.frd[0]==2 and r.target.box[0]==120
        if i==8:
            assert r.reason=='LOCK_LOST' and r.frd is None
        if i==9:
            assert r.target and r.target.box[0]==120
    for i in range(40):
        r=tracker.update([other],depth,1+(i+10)/30,k)
        assert r.locked_id==key and r.frd is None
    r=tracker.update([target],depth,3.,k)
    assert r.reason=='AMBIGUOUS_RESET' and r.frd is None
    tracker.reset()
    for i in range(6):
        r=tracker.update([target,(.7,[125,125,60,80])],depth,4+i/30,k)
        assert len(tracker.previous)==1
    assert r.reason=='OK'
    print('PASS ByteTrack: locked ID, low score, distractor, loss, recovery and depth')

if __name__=='__main__':
    check()


def check_npu():
    import cv2
    from bench import prepare, decode, init_bundled_runtime
    from rknnlite.api import RKNNLite
    model = RKNNLite()
    try:
        if model.load_rknn('meter.rknn') or init_bundled_runtime(model):
            raise RuntimeError('Cannot initialize NPU')
        im,tr = prepare(cv2.imread('sample.jpg'))
        tracks = MeterTracks()
        for i in range(5):
            boxes = decode(model.inference(inputs=[im],data_format=['nhwc']),tr,.10)
            detections = tracks.associate(boxes)
            ids = [d.track_id for d in detections if d.track_id is not None]
            if i==0:
                first = ids
            if len(ids)!=1 or ids!=first:
                raise RuntimeError(f'Unstable ID on reference image: {ids}')
        print('PASS RKNN -> ByteTrack, repeated image ID', first[0])
    finally:
        model.release()
