"""One-class YOLOv8n raw-head smoke test. No camera, network or PX4."""
from pathlib import Path
import time
import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent


def prepare(bgr):
    h,w = bgr.shape[:2]
    scale = 640/max(h,w)
    W,H = round(w*scale),round(h*scale)
    x,y = (640-W)//2,(640-H)//2
    image = np.full((640,640,3),114,np.uint8)
    image[y:y+H,x:x+W] = cv2.cvtColor(cv2.resize(bgr,(W,H)),cv2.COLOR_BGR2RGB)
    return image[None], (x,y,scale,w,h)


def decode(outputs, transform, threshold=.35):
    if outputs is None or len(outputs)!=6:
        raise ValueError('Expected 3 DFL and 3 class tensors')
    px,py,scale,width,height = transform
    boxes,scores = [],[]
    for i,stride in enumerate((8,16,32)):
        size = 640//stride
        reg,cls = outputs[2*i:2*i+2]
        if reg.shape!=(1,64,size,size) or cls.shape!=(1,1,size,size):
            raise ValueError((reg.shape,cls.shape))
        conf = 1/(1+np.exp(-np.clip(cls[0,0],-50,50)))
        y,x = np.where(conf>=threshold)
        if len(x)==0:
            continue
        logits = reg[0][:, y, x].T.reshape(-1,4,16).astype(np.float32)
        prob = np.exp(logits-logits.max(axis=2,keepdims=True))
        l,t,r,b = ((prob@np.arange(16,dtype=np.float32))/prob.sum(axis=2)).T
        rects = np.stack([(x+.5-l)*stride-px,(y+.5-t)*stride-py,
                          (l+r)*stride,(t+b)*stride],axis=1)/scale
        boxes.extend(rects.tolist())
        scores.extend(conf[y,x].tolist())
    if not scores:
        return []
    kept = cv2.dnn.NMSBoxes(boxes,scores,threshold,.45)
    result = []
    for i in np.asarray(kept).flatten():
        x,y,w,h = boxes[i]
        x2,y2 = min(width,x+w),min(height,y+h)
        x,y = max(0.,x),max(0.,y)
        if x2>x and y2>y:
            result.append((scores[i],[x,y,x2-x,y2-y]))
    return result


def init_bundled_runtime(model):
    """Select the packaged ARM64 runtime without modifying /usr/lib."""
    from rknnlite.api import rknn_lite

    # Lite2 2.3.2 checks hard-coded paths before calling the dynamic loader.
    # Override only the resolver for this single-threaded benchmark's init.
    library = (ROOT / "librknnrt.so").resolve(strict=True)
    runtime = rknn_lite.RKNNRuntime

    class BundledRuntime(runtime):
        def _get_rknn_api_lib_path(self):
            print(f"RKNN runtime: {library}", flush=True)
            return str(library)

    rknn_lite.RKNNRuntime = BundledRuntime
    try:
        return model.init_runtime()
    finally:
        rknn_lite.RKNNRuntime = runtime


def main():
    from rknnlite.api import RKNNLite
    model = RKNNLite()
    try:
        if model.load_rknn(str(ROOT/'meter.rknn')):
            raise RuntimeError('Loading meter.rknn failed')
        if init_bundled_runtime(model):
            raise RuntimeError('NPU model initialization failed')
        image, transform = prepare(cv2.imread(str(ROOT/'sample.jpg')))
        times = []
        for i in range(105):
            t = time.perf_counter()
            outputs = model.inference(inputs=[image],data_format=['nhwc'])
            t1 = time.perf_counter()
            results = decode(outputs,transform)
            if i>=5:
                times.append([t1-t,time.perf_counter()-t])
        print('score and [x,y,w,h]:',results[:3])
        print('NPU calls/s, calls+decode/s (same image):',1/np.mean(times,axis=0))
        print('p95 ms:',np.percentile(times,95,axis=0)*1000)
        if not results:
            raise RuntimeError('No detection on reference image')
    finally:
        model.release()


if __name__=='__main__':
    main()
