"""Desktop YOLO backend for the shared RGB-D meter tracker."""
from ultralytics.trackers.byte_tracker import BYTETracker
from meter_core import MeterBase, Detection, suppress, nearby


class DesktopMeter(MeterBase):
    tracker_type = BYTETracker
    associate = MeterBase.associate_raw

    def detect(self, model, image, cls):
        pred = model.predict(image,classes=[cls],conf=self.low,rect=False,
                             imgsz=640,iou=.45,verbose=False)[0]
        return [Detection(tuple(row[:4]),row[4],None) for row in pred.boxes.data.cpu().tolist()]
