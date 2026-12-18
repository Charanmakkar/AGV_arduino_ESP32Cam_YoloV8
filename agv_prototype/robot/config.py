"""Typed configuration with YAML overlay. Defaults mirror config/robot.yaml."""
from __future__ import annotations

import os
from dataclasses import dataclass, field, fields, is_dataclass
from typing import Any, Dict, List, Optional


@dataclass
class WheelPins:
    in1: int = 17
    in2: int = 27
    enable: Optional[int] = 12


@dataclass
class DriveConfig:
    left: WheelPins = field(default_factory=lambda: WheelPins(17, 27, 12))
    right: WheelPins = field(default_factory=lambda: WheelPins(22, 23, 13))
    invert_left: bool = False
    invert_right: bool = False
    wheel_base_m: float = 0.15
    max_speed_mps: float = 0.30
    min_duty: float = 0.35
    max_duty: float = 1.0
    pwm_hz: int = 1000
    cmd_timeout_s: float = 0.5


@dataclass
class SonarPins:
    trigger: int = 5
    echo: int = 6


@dataclass
class UltrasonicConfig:
    max_distance_m: float = 2.0
    sensors: Dict[str, SonarPins] = field(default_factory=lambda: {
        "front": SonarPins(5, 6), "left": SonarPins(16, 20), "right": SonarPins(21, 26)})


@dataclass
class CameraConfig:
    source: str = "usb"
    index: int = 0
    width: int = 640
    height: int = 480
    fps: int = 30
    process_width: int = 320
    rotate_180: bool = False


@dataclass
class ControlConfig:
    hz: float = 10.0
    linear_speed_mps: float = 0.15
    stop_distance_m: float = 0.30
    turn_clear_m: float = 0.45
    roam_turn_rad_s: float = 0.9
    require_range_sensor: bool = True
    sensor_timeout_s: float = 0.5
    yolo_every_n: int = 2


@dataclass
class LaneConfig:
    hsv_lower: List[int] = field(default_factory=lambda: [20, 100, 100])
    hsv_upper: List[int] = field(default_factory=lambda: [35, 255, 255])
    roi_top_frac: float = 0.5
    kp: float = 1.2
    ki: float = 0.0
    kd: float = 0.15
    max_angular: float = 1.0


@dataclass
class ObstacleConfig:
    corridor_frac: float = 0.5
    min_bottom_frac: float = 0.6
    color_min_area: int = 400
    yolo_weights: str = "yolov8n.pt"
    yolo_conf: float = 0.4
    yolo_imgsz: int = 320
    yolo_classes: List[int] = field(default_factory=lambda: [0, 24, 39, 41, 56, 57, 58, 59, 60, 62, 63, 28])


@dataclass
class TelemetryConfig:
    mqtt_enabled: bool = False
    host: str = "localhost"
    port: int = 1883
    topic: str = "agv/status"
    period_s: float = 1.0


@dataclass
class RobotConfig:
    drive: DriveConfig = field(default_factory=DriveConfig)
    ultrasonic: UltrasonicConfig = field(default_factory=UltrasonicConfig)
    camera: CameraConfig = field(default_factory=CameraConfig)
    control: ControlConfig = field(default_factory=ControlConfig)
    lane: LaneConfig = field(default_factory=LaneConfig)
    obstacle: ObstacleConfig = field(default_factory=ObstacleConfig)
    telemetry: TelemetryConfig = field(default_factory=TelemetryConfig)


def _apply(obj: Any, data: Dict[str, Any], path: str = "") -> None:
    """Recursively overlay `data` onto dataclass `obj`; unknown keys raise (catches typos)."""
    known = {f.name: f for f in fields(obj)}
    for key, val in data.items():
        if key not in known:
            raise KeyError(f"Unknown config key '{path}{key}' (valid: {', '.join(known)})")
        cur = getattr(obj, key)
        if is_dataclass(cur) and isinstance(val, dict):
            _apply(cur, val, f"{path}{key}.")
        elif key == "sensors" and isinstance(val, dict):
            setattr(obj, key, {n: SonarPins(**p) for n, p in val.items()})
        else:
            setattr(obj, key, val)


def load_config(path: Optional[str] = None) -> RobotConfig:
    cfg = RobotConfig()
    if path:
        import yaml
        with open(path, "r", encoding="utf-8") as fh:
            data = yaml.safe_load(fh) or {}
        _apply(cfg, data)
    return cfg


def default_config_path() -> str:
    return os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "config", "robot.yaml")
