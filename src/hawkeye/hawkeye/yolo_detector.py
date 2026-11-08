"""
yolo_detector.py — YOLOv8n inference at 30 Hz via TensorRT (Jetson) or CPU fallback

On Jetson (TensorRT available):
  The model is loaded from a .engine file pre-exported via:
    yolo export model=yolov8n.pt format=engine imgsz=640 half=True device=0

On dev machines (no TensorRT):
  Falls back to ultralytics CPU inference.

Outputs per frame:
  List of Detection(x_cx, y_cy, w_px, h_px, conf, class_id)
  in original image pixel coordinates (not normalised).

Detections are filtered to class_id == UAV_CLASS_ID (default: 0 = 'person',
override to match your fine-tuned class index).

Public API:
  det = YOLODetector(engine_path="yolov8n.engine", img_w=1280, img_h=720)
  dets = det.infer(frame_bgr)   # returns List[Detection]
"""

from __future__ import annotations
import numpy as np
from dataclasses import dataclass
from typing import List, Optional
import logging

logger = logging.getLogger(__name__)


@dataclass
class Detection:
    x_cx: float   # centre x (pixel)
    y_cy: float   # centre y (pixel)
    w_px: float   # bounding box width (pixel)
    h_px: float   # bounding box height (pixel)
    conf: float   # confidence score
    cls:  int     # class ID


class YOLODetector:
    UAV_CLASS_ID = 0       # Update to match fine-tuned model class index
    CONF_THRESHOLD = 0.40
    IOU_THRESHOLD  = 0.45

    def __init__(
        self,
        engine_path: str = "yolov8n.engine",
        img_w: int = 1280,
        img_h: int = 720,
        use_trt: bool = True,
        uav_class_id: int = 0,
    ) -> None:
        self.UAV_CLASS_ID = uav_class_id
        self._w = img_w
        self._h = img_h
        self._model = None
        self._use_trt = False

        if use_trt:
            self._try_load_trt(engine_path)

        if not self._use_trt:
            self._load_ultralytics()

    # ── Loader helpers ────────────────────────────────────────────────────────
    def _try_load_trt(self, engine_path: str) -> None:
        try:
            from ultralytics import YOLO
            self._model = YOLO(engine_path, task="detect")
            self._use_trt = True
            logger.info("YOLODetector: TensorRT engine loaded from %s", engine_path)
        except Exception as e:
            logger.warning("YOLODetector: TensorRT load failed (%s), using CPU", e)

    def _load_ultralytics(self) -> None:
        try:
            from ultralytics import YOLO
            self._model = YOLO("yolov8n.pt")
            logger.info("YOLODetector: CPU inference (ultralytics)")
        except ImportError:
            logger.error("YOLODetector: ultralytics not installed — no detections")
            self._model = None

    # ── Inference ─────────────────────────────────────────────────────────────
    def infer(self, frame_bgr: np.ndarray) -> List[Detection]:
        """Run inference on a BGR frame, return filtered detections."""
        if self._model is None:
            return []

        try:
            results = self._model.predict(
                source=frame_bgr,
                conf=self.CONF_THRESHOLD,
                iou=self.IOU_THRESHOLD,
                verbose=False,
                device="cuda:0" if self._use_trt else "cpu",
            )
        except Exception as e:
            logger.warning("YOLODetector.infer: %s", e)
            return []

        detections: List[Detection] = []
        if not results:
            return detections

        boxes = results[0].boxes
        if boxes is None:
            return detections

        for box in boxes:
            cls_id = int(box.cls[0])
            if cls_id != self.UAV_CLASS_ID:
                continue
            conf = float(box.conf[0])
            # box.xywh returns [cx, cy, w, h] in pixel coords
            xywh = box.xywh[0].cpu().numpy()
            detections.append(Detection(
                x_cx=float(xywh[0]),
                y_cy=float(xywh[1]),
                w_px=float(xywh[2]),
                h_px=float(xywh[3]),
                conf=conf,
                cls=cls_id,
            ))

        return detections

    def warmup(self, n: int = 3) -> None:
        """Warm up TensorRT engine with dummy frames."""
        if self._model is None:
            return
        dummy = np.zeros((self._h, self._w, 3), dtype=np.uint8)
        for _ in range(n):
            self.infer(dummy)
        logger.info("YOLODetector: warmup complete (%d frames)", n)
