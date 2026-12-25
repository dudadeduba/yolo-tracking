"""Compare on-board detections with desktop FP32 on five matching RGB images."""
import json
from pathlib import Path
import sys
import cv2
import numpy as np
from ultralytics import YOLO


def iou(a,b):
    x,y,w,h=a
    u,v,r,s=b
    overlap=max(0,min(x+w,u+r)-max(x,u))*max(0,min(y+h,v+s)-max(y,v))
    return overlap/(w*h+r*s-overlap)


def main(folder):
    model=YOLO(Path(__file__).resolve().parents[1]/'runs/detect/multimeter2_yolov8n_aug/weights/best.pt')
    images=[]
    passed=True
    for sec in (5,12,19,28,35):
        path=folder/f'frame{sec}.png'
        board=[box for score,box in json.loads(path.with_suffix('.json').read_text())['boxes'] if score>=.35]
        image=cv2.imread(str(path))
        pred=model.predict(image,conf=.35,iou=.45,imgsz=640,rect=False,device='cpu',verbose=False)[0]
        pc=[[x,y,X-x,Y-y] for x,y,X,Y,*_ in pred.boxes.data.tolist()]
        overlap=iou(pc[0],board[0]) if len(board)==len(pc)==1 else 0.
        good=overlap>=.5 if sec<35 else not board and not pc
        print(f'{sec}s RKNN={len(board)}, PT={len(pc)}, IoU={overlap:.2f}', 'OK' if good else 'FAIL')
        passed &= good
        for boxes,color in ((board,(0,255,0)),(pc,(255,160,0))):
            for x,y,w,h in boxes:
                cv2.rectangle(image,(int(x),int(y)),(int(x+w),int(y+h)),color,2)
        cv2.putText(image,f'{sec}s  IoU={overlap:.2f}',(12,35),0,.85,(255,255,255),2)
        images.append(cv2.resize(image,(480,360)))
    images.append(np.zeros_like(images[0]))
    cv2.putText(images[-1],'RKNN',(40,150),0,1,(0,255,0),2)
    cv2.putText(images[-1],'PyTorch',(40,210),0,1,(255,160,0),2)
    if not cv2.imwrite(str(folder/'compare.jpg'),np.vstack([np.hstack(images[:3]),np.hstack(images[3:])])):
        raise IOError('Cannot save comparison sheet')
    return passed


if __name__=='__main__':
    sys.exit(0 if main(Path(sys.argv[1])) else 1)
