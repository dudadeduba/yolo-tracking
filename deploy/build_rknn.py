from pathlib import Path
from rknn.api import RKNN

root = Path(__file__).resolve().parent
model = RKNN(verbose=False)
try:
    def check(code):
        if code != 0:
            raise RuntimeError(f'RKNN failed: {code}')
    check(model.config(target_platform='rk3588',mean_values=[[0,0,0]],std_values=[[255,255,255]]))
    check(model.load_onnx(model=str(root/'build_v2/meter.onnx')))
    check(model.build(do_quantization=True,dataset=str(root/'build_v2/calibration.txt')))
    check(model.export_rknn(str(root/'build_v2/meter.rknn')))
finally:
    model.release()
