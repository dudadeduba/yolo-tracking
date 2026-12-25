from pathlib import Path
import cv2
import numpy as np
from host2.meter_tracks import MeterTracks
from edge2.bench import prepare, decode
import onnxruntime as ort
from collections import Counter

def main():
    root = Path(__file__).resolve().parent
    opt=ort.SessionOptions()
    opt.intra_op_num_threads=4
    net=ort.InferenceSession(str(root/'build_v2/meter.onnx'),opt,providers=['CPUExecutionProvider'])
    for path in sorted((root.parent/'videos').glob('video_20261217_*.mp4')):
        video=cv2.VideoCapture(str(path))
        t=MeterTracks()
        counts=Counter()
        frames=0
        while frames<450:
            ok,im=video.read()
            if not ok:
                break
            image,transform=prepare(im)
            boxes=decode(net.run(None,{'images':image.transpose(0,3,1,2).astype(np.float32)/255}),transform,.10)
            counts.update(d.track_id for d in t.associate(boxes) if d.track_id is not None)
            frames+=1
        video.release()
        print(path.name,frames,counts,flush=True)
        assert counts
if __name__=='__main__':
    main()
