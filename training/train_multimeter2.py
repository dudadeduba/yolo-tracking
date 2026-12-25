from pathlib import Path
import json
import yaml
from ultralytics import YOLO

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / 'datasets/multimeter/Multimeter2.v1i.yolov8'
PREP = ROOT / 'training/multimeter2'
PREP.mkdir(exist_ok=True)
config = yaml.safe_load((DATA/'data.yaml').read_text())
counts = {}
excluded = []
for split, folder in [('train','train'),('val','valid'),('test','test')]:
    images = sorted((DATA/folder/'images').glob('*'))
    kept = []
    for image in images:
        if image.stem.lower().startswith('contact_sheet'):
            excluded.append(str(image))
        else:
            kept.append(str(image.resolve()))
    manifest = PREP / (split+'.txt')
    manifest.write_text('\n'.join(kept)+'\n')
    config[split] = str(manifest)
    counts[split] = len(kept)
config['path'] = str(DATA)
data_yaml = PREP/'data.yaml'
data_yaml.write_text(yaml.safe_dump(config,sort_keys=False))
(PREP/'preparation.json').write_text(json.dumps(dict(counts=counts,excluded=excluded),indent=2))
print('Prepared',counts,'excluded',excluded,flush=True)
model = YOLO(str(ROOT/'runs/detect/multimeter_yolov8n_aug/weights/best.pt'))
model.train(
    data=str(data_yaml), epochs=80, patience=20, batch=16, imgsz=640,
    device=0, workers=4, project=str(ROOT/'runs/detect'), name='multimeter2_yolov8n_aug',
    optimizer='AdamW', lr0=0.001, seed=0, close_mosaic=10,
    hsv_h=.012, hsv_s=.45, hsv_v=.35, degrees=15, translate=.1,
    scale=.5, shear=2., fliplr=.5, flipud=0., mosaic=.8, mixup=0.,
)
