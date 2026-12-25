"""Receive optional Host_2 samples and compare the same pixels with best.pt locally."""
import base64
import json
from pathlib import Path
import sys


def main():
    folder = Path(sys.argv[1])
    collect = '--collect' in sys.argv[2:]
    if collect:
        folder.mkdir(parents=True, exist_ok=False)
        print('Training images:', folder.resolve())
    frames = []
    expected = None
    for line in sys.stdin:
        if collect and line.startswith('JOINT_COMPLETE '):
            expected = int(line.split()[1])
            continue
        if not line.startswith('JOINT_SAMPLE '):
            print(line, end='')
            continue
        _, stamp, boxes, data = line.split()
        if len(frames) >= (90 if collect else 3) or not stamp.isdecimal():
            raise ValueError('Unexpected sample')
        folder.mkdir(exist_ok=True)
        path = folder / f'{stamp}.png'
        image = base64.b64decode(data, validate=True)
        if not image.startswith(b'\x89PNG\r\n\x1a\n') or not image.endswith(b'IEND\xaeB\x60\x82'):
            raise ValueError('Incomplete PNG')
        predictions = json.loads(boxes)
        with path.open('xb') as output:
            output.write(image)
        frames.append((path, predictions))
        if collect:
            with (folder / 'predictions.jsonl').open('a') as manifest:
                print(json.dumps({'file': path.name, 'rknn_xywh_scores_first': predictions}), file=manifest)
            if len(frames) % 10 == 0:
                print('Received RGB frames:', len(frames))
    if collect:
        if not frames or expected != len(frames):
            raise RuntimeError(f'Incomplete capture: received {len(frames)}, expected {expected}')
        print('Saved RGB frames for manual labeling:', len(frames))
        return
    if not frames:
        print('No comparison samples received.')
        return

    from ultralytics import YOLO
    root = Path(__file__).resolve().parents[2]
    model = YOLO(root / 'runs/detect/multimeter_yolov8n_aug/weights/best.pt')
    print('Samples:', folder.resolve())
    for path, board in frames:
        result = model.predict(str(path), imgsz=640, rect=False, conf=.35,
                               iou=.45, device='cpu', verbose=False)[0]
        reference = [[score, [x, y, x2-x, y2-y]]
                     for x, y, x2, y2, score, _ in result.boxes.data.tolist()]
        records = {'RKNN': board, 'best.pt': reference}
        path.with_suffix('.json').write_text(json.dumps(records, indent=2))
        print(path.name, '[confidence, x, y, width, height]')
        for name, boxes in records.items():
            print(name, [[round(score, 3), *map(round, box)] for score, box in boxes])


if __name__ == '__main__':
    main()
