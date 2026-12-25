"""Export 3 regression + 3 class logits for a one-class YOLOv8n. Run from project root."""
from pathlib import Path
import random
import cv2
import numpy as np
import torch
import onnx
from ultralytics import YOLO

root = Path(__file__).resolve().parents[1]
dataset = root/'datasets/multimeter/Multimeter2.v1i.yolov8'
work = root/'deploy/build_v2'
cal = work/'cal'
cal.mkdir(parents=True, exist_ok=True)
net = YOLO(root/'runs/detect/multimeter2_yolov8n_aug/weights/best.pt').model.cpu().float().eval()
assert net.names == {0:'multimeter'}
net.fuse()
head = net.model[-1]
assert head.reg_max == 16 and list(head.stride.tolist()) == [8,16,32]


def branches(x):
    return tuple(y for i, a in enumerate(x) for y in (head.cv2[i](a), head.cv3[i](a)))


head.forward = branches
torch.set_num_threads(4)
inputs = torch.zeros(1,3,640,640)
path = work/'meter.onnx'
torch.onnx.export(net, inputs, str(path), opset_version=12, dynamo=False,
                  input_names=['images'], output_names=[f'{s}_{k}' for s in ('s8','s16','s32') for k in ('box','cls')])
onnx.checker.check_model(str(path))
images = [Path(p) for p in (root/'training/multimeter2/train.txt').read_text().splitlines()]
with (work/'calibration.txt').open('w') as f:
    for i, image in enumerate(random.Random(42).sample(images, 96)):
        bgr = cv2.imread(str(image))
        h,w = bgr.shape[:2]
        scale = 640/max(w,h)
        W,H = round(w*scale),round(h*scale)
        out = np.full((640,640,3),114,np.uint8)
        y,x=(640-H)//2,(640-W)//2
        out[y:y+H,x:x+W] = cv2.resize(bgr,(W,H))
        dest=cal/f'{i:03}.png'
        assert cv2.imwrite(str(dest),out)
        print(dest,file=f)
print(path)
