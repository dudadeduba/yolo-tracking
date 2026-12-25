"""Replay full RGB recordings with FP32 raw heads and the board decoder and tracker."""
from pathlib import Path
import sys,json
import numpy as np
import torch,cv2
from ultralytics import YOLO
root=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(root/'deploy/host2'),str(root/'px4_rgbd_follow_v2')]
from meter_tracks import MeterTracks
from edge2.bench import decode,prepare

@torch.inference_mode()
def main():
    out=root/'deploy/build_v2/audit'
    out.mkdir(exist_ok=True)
    cv2.setNumThreads(1)
    net=YOLO(root/'runs/detect/multimeter2_yolov8n_aug/weights/best.pt').model.float().eval()
    net.fuse()
    head=net.model[-1]
    head.forward=lambda x:tuple(y for i,a in enumerate(x) for y in (head.cv2[i](a),head.cv3[i](a)))
    net.cuda()
    for path in sorted((root/'videos').glob('video_20261217_*.mp4')):
        cap=cv2.VideoCapture(str(path))
        fps=cap.get(5)
        tracker=MeterTracks()
        rows=[]
        while True:
            frames=[]
            for _ in range(24):
                ok,im=cap.read()
                if not ok: break
                frames.append(im)
            if not frames: break
            batch,tr=zip(*(prepare(im) for im in frames))
            x=torch.from_numpy(np.concatenate(batch)).cuda().permute(0,3,1,2).float()/255
            ys=[z.cpu().numpy() for z in net(x)]
            for i,img in enumerate(frames):
                boxes=decode([v[i:i+1] for v in ys],tr[i],.10)
                ds=tracker.associate(boxes)
                ids=[d.track_id for d in ds if d.track_id is not None]
                row=dict(frame=len(rows),seconds=len(rows)/fps,ids=ids,tracks=[vars(d) for d in ds],boxes=boxes)
                if len(ids)>1 or sum(s>=.35 for s,b in boxes)>1:
                    for d in ds:
                        x1,y1,x2,y2=map(round,d.box)
                        cv2.rectangle(img,(x1,y1),(x2,y2),(0,255,255),3)
                        cv2.putText(img,f'{d.track_id} {d.confidence:.2f}',(x1,max(23,y1-4)),0,.7,(0,255,255),2)
                    cv2.imwrite(str(out/f'{path.stem}_{len(rows):05d}.jpg'),img)
                rows.append(row)
        assert len(rows)==int(cap.get(7))
        cap.release()
        (out/(path.stem+'.json')).write_text(json.dumps(rows))
        print(path,len(rows),'multi id',sum(len(r['ids'])>1 for r in rows),'multi high',sum(sum(s>=.35 for s,b in r['boxes'])>1 for r in rows),'multi low',sum(len(r['boxes'])>1 for r in rows),flush=True)
if __name__=='__main__': main()
