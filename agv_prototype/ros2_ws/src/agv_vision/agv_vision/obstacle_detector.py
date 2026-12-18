"""Obstacle detection (Algorithm 2, vision half).

Two interchangeable detectors share one interface -> List[Detection]:

* YoloObstacleDetector   - Ultralytics YOLOv8n (learned; the main method).
* ColorObstacleDetector  - HSV colour blobs (red by default). Useful as a fast
  fallback because COCO-pretrained YOLO does NOT recognise plain Gazebo boxes or
  cylinders; either fine-tune YOLO on your simulated obstacles (see
  scripts/train_obstacle_yolo.py) or use this detector for the simulation phase.

No ROS dependency in this file.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np


@dataclass
class Detection:
    x1: int
    y1: int
    x2: int
    y2: int
    label: str
    conf: float

    @property
    def cx(self) -> float:
        return 0.5 * (self.x1 + self.x2)

    @property
    def area(self) -> int:
        return max(0, self.x2 - self.x1) * max(0, self.y2 - self.y1)


# --------------------------------------------------------------------------
# Colour-based detector (fallback / simulation-friendly)
# --------------------------------------------------------------------------
class ColorObstacleDetector:
    """Detects red obstacles (two hue ranges because red wraps around H=0/180)."""

    def __init__(self, min_area: int = 400,
                 ranges: Optional[Sequence[Tuple[Tuple[int, int, int], Tuple[int, int, int]]]] = None,
                 label: str = "obstacle"):
        self.min_area = min_area
        self.label = label
        self.ranges = ranges or [((0, 120, 70), (10, 255, 255)), ((170, 120, 70), (179, 255, 255))]

    def detect(self, frame_bgr: np.ndarray) -> List[Detection]:
        hsv = cv2.cvtColor(cv2.GaussianBlur(frame_bgr, (5, 5), 0), cv2.COLOR_BGR2HSV)
        mask = np.zeros(hsv.shape[:2], np.uint8)
        for lo, hi in self.ranges:
            mask |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        dets: List[Detection] = []
        for c in contours:
            area = cv2.contourArea(c)
            if area < self.min_area:
                continue
            x, y, w, h = cv2.boundingRect(c)
            conf = float(min(1.0, area / (frame_bgr.shape[0] * frame_bgr.shape[1] * 0.05)))
            dets.append(Detection(x, y, x + w, y + h, self.label, conf))
        return dets


# --------------------------------------------------------------------------
# YOLO detector
# --------------------------------------------------------------------------
def pick_device(preferred: str = "auto") -> str:
    """'auto' -> cuda:0 if available, else mps (Apple Silicon), else cpu."""
    if preferred != "auto":
        return preferred
    try:
        import torch
        if torch.cuda.is_available():
            return "cuda:0"
        if getattr(torch.backends, "mps", None) and torch.backends.mps.is_available():
            return "mps"
    except Exception:
        pass
    return "cpu"


class YoloObstacleDetector:
    def __init__(self, weights: str = "yolov8n.pt", conf: float = 0.4, imgsz: int = 320,
                 device: str = "auto", classes: Optional[Sequence[int]] = None):
        from ultralytics import YOLO  # imported lazily so the rest works without it
        # task='detect' lets Ultralytics load exported models too (e.g. 'yolov8n.onnx' or the
        # 'yolov8n_ncnn_model' folder), which are usually much faster than .pt on a Raspberry Pi.
        self.model = YOLO(weights, task="detect")
        self.conf = conf
        self.imgsz = imgsz
        self.device = pick_device(device)
        self.classes = list(classes) if classes else None

    def detect(self, frame_bgr: np.ndarray) -> List[Detection]:
        results = self.model.predict(
            frame_bgr, conf=self.conf, imgsz=self.imgsz, device=self.device,
            classes=self.classes, verbose=False,
        )
        dets: List[Detection] = []
        r = results[0]
        names = r.names
        for b in r.boxes:
            x1, y1, x2, y2 = (int(v) for v in b.xyxy[0].tolist())
            dets.append(Detection(x1, y1, x2, y2, names[int(b.cls[0])], float(b.conf[0])))
        return dets


# --------------------------------------------------------------------------
# "Is it in my way?" logic
# --------------------------------------------------------------------------
def in_path(det: Detection, frame_w: int, frame_h: int,
            corridor_frac: float = 0.5, min_bottom_frac: float = 0.6,
            min_area_frac: float = 0.0) -> bool:
    """True if the detection overlaps the central driving corridor and is close.

    corridor_frac    : width of the corridor as a fraction of the frame (centred).
    min_bottom_frac  : box bottom edge must be below this fraction of frame height
                       (lower in the image == closer to the robot).
    min_area_frac    : alternative closeness cue - box area / frame area.
    """
    half = corridor_frac * frame_w / 2.0
    lo, hi = frame_w / 2.0 - half, frame_w / 2.0 + half
    overlaps = det.x2 >= lo and det.x1 <= hi
    close = det.y2 >= min_bottom_frac * frame_h or (
        min_area_frac > 0 and det.area >= min_area_frac * frame_w * frame_h)
    return bool(overlaps and close)


def draw_detections(frame_bgr: np.ndarray, dets: Sequence[Detection],
                    flags: Optional[Sequence[bool]] = None) -> np.ndarray:
    out = frame_bgr.copy()
    for i, d in enumerate(dets):
        hit = bool(flags[i]) if flags is not None else False
        col = (0, 0, 255) if hit else (0, 200, 255)
        cv2.rectangle(out, (d.x1, d.y1), (d.x2, d.y2), col, 2)
        cv2.putText(out, f"{d.label} {d.conf:.2f}", (d.x1, max(14, d.y1 - 5)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1)
    return out
