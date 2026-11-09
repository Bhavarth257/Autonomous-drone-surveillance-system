"""
detector.py — YOLO person detection and appearance fingerprints.
"""
import cv2
import numpy as np

COCO_PERSON = 0
HIST_BINS = 16


class PersonDetector:
    """YOLOv8 person detector. Runs on the GPU when there is one."""

    def __init__(self, model_path, imgsz=960, conf=0.35):
        import torch
        from ultralytics import YOLO
        self.model = YOLO(model_path)
        self.imgsz = imgsz
        self.conf = conf
        self.device = 0 if torch.cuda.is_available() else 'cpu'

    def detect(self, bgr):
        """Returns [((x_center, y_center, w, h), confidence), ...] in pixels."""
        result = self.model.predict(bgr, imgsz=self.imgsz, conf=self.conf, classes=[COCO_PERSON],
                                    device=self.device, verbose=False)[0]
        return [(tuple(float(v) for v in b.xywh[0]), float(b.conf[0])) for b in result.boxes]


def appearance(bgr, box):
    """
    Colour fingerprint of a person: hue/saturation histograms of the torso and
    the legs, concatenated and normalised to sum 1. None if the box is too small.
    """
    x_c, y_c, w, h = box
    if w < 8 or h < 20:
        return None
    # Central strip of the box: mostly person, little background.
    x0 = max(int(x_c - w * 0.25), 0)
    x1 = min(int(x_c + w * 0.25), bgr.shape[1])
    top = y_c - h / 2
    parts = []
    for a, b in ((0.20, 0.55), (0.55, 0.90)):  # torso, legs
        crop = bgr[max(int(top + a * h), 0):min(int(top + b * h), bgr.shape[0]), x0:x1]
        if crop.size == 0:
            return None
        hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
        parts.append(cv2.calcHist([hsv], [0, 1], None, [HIST_BINS, 4], [0, 180, 0, 256]).ravel())
    hist = np.concatenate(parts)
    total = hist.sum()
    return hist / total if total > 0 else None
