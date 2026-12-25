import cv2
from pathlib import Path
import onnxruntime as ort
import numpy as np
from edge2.bench import prepare, decode
from ultralytics import YOLO
import shutil

root = Path(__file__).resolve().parents[1]
test = root/'datasets/multimeter/Multimeter2.v1i.yolov8/test/images'
opt = ort.SessionOptions()
opt.intra_op_num_threads=4
net = ort.InferenceSession(str(root/'deploy/build_v2/meter.onnx'), opt,providers=['CPUExecutionProvider'])
pt = YOLO(root/'runs/detect/multimeter2_yolov8n_aug/weights/best.pt')
diff=[]
best=0
for i,p in enumerate(sorted(test.glob('*.jpg'))):
    im=cv2.imread(str(p))
    x,tr=prepare(im)
    result=decode(net.run(None,{'images':x.transpose(0,3,1,2).astype(np.float32)/255}),tr)
    ref=pt.predict(im,imgsz=640,rect=False,conf=.35,iou=.45,verbose=False,device='cpu')[0].boxes
    if result and result[0][0]>best:
        best=result[0][0]
        shutil.copyfile(p,root/'deploy/build_v2/sample.jpg')
        print('reference sample:',result,flush=True)
    if len(ref)!=len(result): print('count mismatch',i)
    if result and len(ref):
        x,y,w,h=result[0][1]
        diff.append(max(abs(ref.xyxy[0].numpy()-[x,y,x+w,y+h])))
print('compared',len(diff),'max coordinate error',max(diff))
