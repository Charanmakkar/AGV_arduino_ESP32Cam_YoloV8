"""Classical lane / path-marker detection (Algorithm 1 in the report).

Pipeline: ROI mask -> HSV threshold -> Canny -> probabilistic Hough
          -> lane centre -> normalised lateral offset -> PID steering.

This module has NO ROS dependency, so it can be unit-tested and run on a
Mac (webcam / video / image) as well as inside the ROS2 node.

Sign convention
---------------
offset_norm  in [-1, 1]:  > 0  lane centre is to the RIGHT of the image centre
                          < 0  lane centre is to the LEFT
ROS convention: angular.z > 0 turns LEFT (counter-clockwise), so the steering
command is the NEGATED PID output (lane on the right -> turn right -> z < 0).
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import cv2
import numpy as np


@dataclass
class LaneParams:
    roi_top_frac: float = 0.5            # keep rows below this fraction of the frame
    hsv_lower: Tuple[int, int, int] = (20, 100, 100)   # yellow lane (OpenCV H: 0-179)
    hsv_upper: Tuple[int, int, int] = (35, 255, 255)
    blur_ksize: int = 5                  # must be odd
    morph_ksize: int = 5
    canny_low: int = 50
    canny_high: int = 150
    hough_threshold: int = 20
    hough_min_line_length: int = 20
    hough_max_line_gap: int = 30
    min_angle_deg: float = 20.0          # ignore segments flatter than this (vs. horizontal)
    min_mask_pixels: int = 150           # below this we declare "lane lost"


@dataclass
class LaneResult:
    found: bool = False
    offset_norm: float = 0.0             # normalised lateral offset in [-1, 1]
    center_x: Optional[float] = None     # lane centre (px, full-frame coordinates)
    method: str = "none"                 # "hough" | "centroid" | "none"
    roi_top: int = 0                     # y of ROI top edge in the full frame
    mask: Optional[np.ndarray] = None    # binary mask (ROI-sized)
    segments: List[Tuple[int, int, int, int]] = field(default_factory=list)  # full-frame coords


class LaneDetector:
    def __init__(self, params: Optional[LaneParams] = None):
        self.p = params or LaneParams()

    def detect(self, frame_bgr: np.ndarray) -> LaneResult:
        p = self.p
        h, w = frame_bgr.shape[:2]
        roi_top = int(h * p.roi_top_frac)
        roi = frame_bgr[roi_top:, :]
        roi_h = roi.shape[0]

        k = p.blur_ksize | 1  # force odd
        blurred = cv2.GaussianBlur(roi, (k, k), 0)
        hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, np.array(p.hsv_lower, np.uint8), np.array(p.hsv_upper, np.uint8))

        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (p.morph_ksize, p.morph_ksize))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        result = LaneResult(roi_top=roi_top, mask=mask)

        if cv2.countNonZero(mask) < p.min_mask_pixels:
            return result  # lane lost

        edges = cv2.Canny(mask, p.canny_low, p.canny_high)
        lines = cv2.HoughLinesP(
            edges, 1, np.pi / 180, p.hough_threshold,
            minLineLength=p.hough_min_line_length, maxLineGap=p.hough_max_line_gap,
        )

        xs, weights = [], []
        y_ref = roi_h - 1  # extrapolate every segment to the bottom edge of the ROI
        min_slope_dy_dx = math.tan(math.radians(p.min_angle_deg))
        if lines is not None:
            # HoughLinesP returns (N,1,4) in most OpenCV builds but (N,4) in some newer ones
            for x1, y1, x2, y2 in np.asarray(lines).reshape(-1, 4):
                dx, dy = x2 - x1, y2 - y1
                if dy == 0 or abs(dy) < abs(dx) * min_slope_dy_dx:
                    continue  # near-horizontal: not a lane boundary
                x_at_ref = x1 + (y_ref - y1) * dx / dy
                xs.append(x_at_ref)
                weights.append(math.hypot(dx, dy))
                result.segments.append((int(x1), int(y1 + roi_top), int(x2), int(y2 + roi_top)))

        if xs:
            center_x = float(np.average(xs, weights=weights))
            result.method = "hough"
        else:
            m = cv2.moments(mask, binaryImage=True)
            if m["m00"] <= 0:
                return result
            center_x = m["m10"] / m["m00"]
            result.method = "centroid"

        center_x = float(np.clip(center_x, 0, w - 1))
        result.found = True
        result.center_x = center_x
        result.offset_norm = float(np.clip((center_x - w / 2.0) / (w / 2.0), -1.0, 1.0))
        return result


class PID:
    """Minimal PID with output clamp and integral anti-windup."""

    def __init__(self, kp=1.0, ki=0.0, kd=0.1, out_limit=1.0, i_limit=1.0):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.out_limit, self.i_limit = out_limit, i_limit
        self.reset()

    def reset(self):
        self._i = 0.0
        self._prev_e: Optional[float] = None
        self._prev_t: Optional[float] = None

    def update(self, error: float, now: Optional[float] = None) -> float:
        now = time.monotonic() if now is None else now
        dt = 0.0 if self._prev_t is None else max(now - self._prev_t, 1e-3)
        if dt > 0.0:
            self._i = float(np.clip(self._i + error * dt, -self.i_limit, self.i_limit))
            d = (error - self._prev_e) / dt
        else:
            d = 0.0
        self._prev_e, self._prev_t = error, now
        out = self.kp * error + self.ki * self._i + self.kd * d
        return float(np.clip(out, -self.out_limit, self.out_limit))


def draw_debug(frame_bgr: np.ndarray, res: LaneResult) -> np.ndarray:
    """Overlay ROI, detected segments, lane centre and offset for visual debugging."""
    out = frame_bgr.copy()
    h, w = out.shape[:2]
    cv2.line(out, (0, res.roi_top), (w, res.roi_top), (255, 200, 0), 1)
    cv2.line(out, (w // 2, res.roi_top), (w // 2, h), (255, 255, 255), 1)  # image centre
    for x1, y1, x2, y2 in res.segments:
        cv2.line(out, (x1, y1), (x2, y2), (0, 255, 0), 2)
    if res.found and res.center_x is not None:
        cx = int(res.center_x)
        cv2.line(out, (cx, res.roi_top), (cx, h), (0, 0, 255), 2)
        txt = f"offset={res.offset_norm:+.2f} ({res.method})"
        col = (0, 255, 0)
    else:
        txt, col = "LANE LOST", (0, 0, 255)
    cv2.putText(out, txt, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, col, 2)
    return out
