"""Main control loop: camera + ultrasonic -> perception -> decision -> motors.

Modes
  lane : follow the yellow lane (classical CV); stop for obstacles seen by camera OR ultrasonic.
  roam : no lane; drive forward and steer around obstacles (ultrasonic + optional camera).
Perception (obstacle detector for the camera)
  none : ultrasonic only (no camera needed)       cv : red-blob detector       yolo : YOLOv8n       both : cv + yolo
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Callable, List, Optional, Sequence

import cv2
import numpy as np

from agv_vision.fusion_logic import FusionConfig, FusionInputs, decide
from agv_vision.lane_detector import LaneDetector, LaneParams, PID, draw_debug
from agv_vision.obstacle_detector import (ColorObstacleDetector, Detection, YoloObstacleDetector,
                                          draw_detections, in_path)
from robot.behaviors import RoamBehavior
from robot.config import RobotConfig
from robot.telemetry import NullTelemetry

REF_WIDTH = 640.0          # pixel thresholds in the config are specified for a 640-px-wide image


@dataclass
class StepInfo:
    v: float = 0.0
    w: float = 0.0
    reason: str = ""
    front_m: float = math.inf
    lane_offset: Optional[float] = None
    obstacle: bool = False
    fps: float = 0.0


class _EveryN:
    """Run an expensive detector only on every n-th frame and reuse the last result in between."""

    def __init__(self, det, n: int):
        self.det, self.n, self._i, self._last = det, max(1, n), 0, []

    def detect(self, frame):
        if self._i % self.n == 0:
            self._last = self.det.detect(frame)
        self._i += 1
        return self._last


def build_detectors(cfg: RobotConfig, perception: str, scale: float, device: str = "auto") -> List:
    dets = []
    if perception in ("cv", "both"):
        dets.append(ColorObstacleDetector(min_area=max(20, int(cfg.obstacle.color_min_area * scale * scale))))
    if perception in ("yolo", "both"):
        yolo = YoloObstacleDetector(cfg.obstacle.yolo_weights, cfg.obstacle.yolo_conf,
                                    cfg.obstacle.yolo_imgsz, device, cfg.obstacle.yolo_classes)
        dets.append(_EveryN(yolo, cfg.control.yolo_every_n))
    return dets


def scaled_lane_params(cfg: RobotConfig, scale: float) -> LaneParams:
    lc = cfg.lane
    d = LaneParams()
    return LaneParams(
        roi_top_frac=lc.roi_top_frac, hsv_lower=tuple(lc.hsv_lower), hsv_upper=tuple(lc.hsv_upper),
        hough_min_line_length=max(5, int(d.hough_min_line_length * scale)),
        hough_max_line_gap=max(5, int(d.hough_max_line_gap * scale)),
        min_mask_pixels=max(20, int(d.min_mask_pixels * scale * scale)),
        morph_ksize=max(3, int(d.morph_ksize * max(scale, 0.6)) | 1),
    )


class RobotController:
    def __init__(self, cfg: RobotConfig, camera, motors, sonar, mode: str = "lane", perception: str = "cv",
                 telemetry=None, show: bool = False, detectors: Optional[Sequence] = None, device: str = "auto",
                 clock: Callable[[], float] = time.monotonic):
        if mode not in ("lane", "roam"):
            raise ValueError("mode must be 'lane' or 'roam'")
        if perception not in ("none", "cv", "yolo", "both"):
            raise ValueError("perception must be none | cv | yolo | both")
        if mode == "lane" and (camera is None or perception == "none"):
            raise ValueError("lane mode needs a camera (use --perception cv|yolo|both)")
        if mode == "roam" and sonar is None and (camera is None or perception == "none"):
            raise ValueError("roam mode needs ultrasonic sensors and/or camera perception")

        self.cfg, self.camera, self.motors, self.sonar = cfg, camera, motors, sonar
        self.clock = clock      # injectable so closed-loop tests can run in simulated time
        self.mode, self.perception, self.show = mode, perception, show
        self.telemetry = telemetry or NullTelemetry()
        self.use_camera = camera is not None and (mode == "lane" or perception != "none")

        cw = cfg.camera.process_width
        self.scale = (cw / REF_WIDTH) if cw else 1.0
        self.lane = LaneDetector(scaled_lane_params(cfg, self.scale))
        self.pid = PID(cfg.lane.kp, cfg.lane.ki, cfg.lane.kd, out_limit=cfg.lane.max_angular)
        self.detectors = list(detectors) if detectors is not None else (
            build_detectors(cfg, perception, self.scale, device) if self.use_camera else [])
        self.roam = RoamBehavior(cfg.control)
        self.fusion_cfg = FusionConfig(
            linear_speed=cfg.control.linear_speed_mps, stop_distance_m=cfg.control.stop_distance_m,
            lane_timeout_s=cfg.control.sensor_timeout_s, vision_timeout_s=cfg.control.sensor_timeout_s,
            range_timeout_s=cfg.control.sensor_timeout_s,
            require_range_sensor=bool(cfg.control.require_range_sensor and sonar is not None))
        self._fps, self._last_tick = 0.0, None
        self.info = StepInfo()

    # ------------------------------------------------------------------
    def _perceive(self, now: float):
        """Returns (frame_small, frame_age_s, lane_result, detections, in_path_flags)."""
        if not self.use_camera:
            return None, 0.0, None, [], []
        frame, t = self.camera.read()
        if frame is None:
            return None, math.inf, None, [], []
        age = max(0.0, now - t)
        if age > self.cfg.control.sensor_timeout_s:
            return None, age, None, [], []
        pw = self.cfg.camera.process_width
        if pw and frame.shape[1] != pw:
            frame = cv2.resize(frame, (pw, int(frame.shape[0] * pw / frame.shape[1])), interpolation=cv2.INTER_AREA)
        h, w = frame.shape[:2]
        lane_res = self.lane.detect(frame) if self.mode == "lane" else None
        dets: List[Detection] = [d for det in self.detectors for d in det.detect(frame)]
        o = self.cfg.obstacle
        flags = [in_path(d, w, h, o.corridor_frac, o.min_bottom_frac) for d in dets]
        return frame, age, lane_res, dets, flags

    def _read_sonar(self):
        """Returns (front, left, right, fresh) with inf = nothing in range, nan = no data."""
        if self.sonar is None:
            return math.inf, math.inf, math.inf, True
        try:
            r = self.sonar.read()
        except Exception:
            return math.nan, math.nan, math.nan, False
        front = r.get("front", math.inf)
        fresh = not math.isnan(front)
        return front, r.get("left", math.inf), r.get("right", math.inf), fresh

    # ------------------------------------------------------------------
    def step(self) -> StepInfo:
        now = self.clock()
        if self._last_tick is not None:
            inst = 1.0 / max(1e-3, now - self._last_tick)
            self._fps = inst if self._fps == 0 else 0.8 * self._fps + 0.2 * inst
        self._last_tick = now

        frame, age, lane_res, dets, flags = self._perceive(now)
        front, left, right, sonar_fresh = self._read_sonar()
        vision_hit = any(flags)
        info = StepInfo(front_m=front, obstacle=vision_hit or (math.isfinite(front) and front < self.cfg.control.stop_distance_m),
                        fps=self._fps)

        if self.mode == "lane":
            steer = 0.0
            if lane_res is not None and lane_res.found:
                steer = -self.pid.update(lane_res.offset_norm, now=now)
                info.lane_offset = lane_res.offset_norm
            else:
                self.pid.reset()
            out = decide(FusionInputs(
                lane_found=bool(lane_res and lane_res.found), lane_age_s=age, steering=steer,
                vision_obstacle=vision_hit, vision_age_s=age,
                range_min_m=front if sonar_fresh and not math.isnan(front) else math.inf,
                range_age_s=0.0 if sonar_fresh else math.inf), self.fusion_cfg)
            info.v, info.w, info.reason = out.linear, out.angular, out.reason
            info.obstacle = out.obstacle_event
        else:
            cam_ok = (not self.use_camera) or frame is not None
            if not cam_ok:
                info.reason = "camera stale -> stop"
            elif self.fusion_cfg.require_range_sensor and not sonar_fresh:
                info.reason = "ultrasonic fault -> stop"
            else:
                side = 0.0
                for d, f in zip(dets, flags):
                    if f and frame is not None:
                        side = 1.0 if d.cx > frame.shape[1] / 2 else -1.0
                        break
                info.v, info.w, info.reason = self.roam.step(front, left, right, vision_hit, side)

        self.motors.drive(info.v, info.w)
        self.info = info
        self.telemetry.publish({
            "t": time.time(), "mode": self.mode, "state": info.reason, "v": round(info.v, 3),
            "w": round(info.w, 3), "front_m": None if not math.isfinite(front) else round(front, 3),
            "obstacle": info.obstacle, "lane_offset": info.lane_offset, "fps": round(self._fps, 1)})

        if self.show and frame is not None:
            view = draw_detections(draw_debug(frame, lane_res) if lane_res is not None else frame, dets, flags)
            cv2.putText(view, f"{info.reason} v={info.v:.2f} w={info.w:+.2f} front={front:.2f}m",
                        (6, view.shape[0] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
            cv2.imshow("agv robot (q to quit)", view)
            if (cv2.waitKey(1) & 0xFF) == ord("q"):
                raise KeyboardInterrupt
        return info

    def run(self, stop_event=None, log_every_s: float = 2.0):
        period = 1.0 / self.cfg.control.hz
        last_log = 0.0
        try:
            while not (stop_event is not None and stop_event.is_set()):
                t0 = time.monotonic()
                info = self.step()
                if t0 - last_log >= log_every_s:
                    last_log = t0
                    off = "  -  " if info.lane_offset is None else f"{info.lane_offset:+.2f}"
                    fr = "clear" if math.isinf(info.front_m) else ("fault" if math.isnan(info.front_m) else f"{info.front_m:.2f}m")
                    print(f"[{self.mode}] {info.reason:<22} v={info.v:.2f} w={info.w:+.2f} "
                          f"front={fr} lane_off={off} {info.fps:.1f} Hz", flush=True)
                time.sleep(max(0.0, period - (time.monotonic() - t0)))
        finally:
            self.motors.stop()
