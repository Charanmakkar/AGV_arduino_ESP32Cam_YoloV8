"""Fusion / decision logic (Algorithm 2, decision half). No ROS dependency.

Safety-first policy from the report: stop/avoid if EITHER the camera OR the
range sensor reports an obstacle. A lost or stale lane also stops the robot.
"""
from __future__ import annotations

from dataclasses import dataclass


@dataclass
class FusionInputs:
    lane_found: bool
    lane_age_s: float            # seconds since last lane message
    steering: float              # angular.z from the lane node (rad/s)
    vision_obstacle: bool
    vision_age_s: float          # seconds since last obstacle message
    range_min_m: float           # nearest range reading in the front sector (inf if none)
    range_age_s: float


@dataclass
class FusionConfig:
    linear_speed: float = 0.2            # m/s while lane-following
    stop_distance_m: float = 0.5
    lane_timeout_s: float = 0.5
    vision_timeout_s: float = 0.5
    range_timeout_s: float = 0.5
    require_range_sensor: bool = False   # if True, a missing range sensor also stops the robot
    avoid_behavior: str = "stop"         # "stop" | "rotate"
    avoid_turn_speed: float = 0.6        # rad/s when avoid_behavior == "rotate"


@dataclass
class FusionOutput:
    linear: float
    angular: float
    obstacle_event: bool
    reason: str                  # for logging / dashboard


def decide(inp: FusionInputs, cfg: FusionConfig) -> FusionOutput:
    vision_fresh = inp.vision_age_s <= cfg.vision_timeout_s
    range_fresh = inp.range_age_s <= cfg.range_timeout_s

    vision_hit = vision_fresh and inp.vision_obstacle
    range_hit = range_fresh and inp.range_min_m < cfg.stop_distance_m
    obstacle = vision_hit or range_hit

    if obstacle:
        src = "+".join(s for s, hit in (("vision", vision_hit), ("range", range_hit)) if hit)
        if cfg.avoid_behavior == "rotate":
            return FusionOutput(0.0, cfg.avoid_turn_speed, True, f"obstacle({src}) -> rotate")
        return FusionOutput(0.0, 0.0, True, f"obstacle({src}) -> stop")

    if cfg.require_range_sensor and not range_fresh:
        return FusionOutput(0.0, 0.0, False, "range sensor stale -> stop")
    if not vision_fresh:
        return FusionOutput(0.0, 0.0, False, "obstacle detector stale -> stop")
    if inp.lane_age_s > cfg.lane_timeout_s or not inp.lane_found:
        return FusionOutput(0.0, 0.0, False, "lane lost -> stop")

    return FusionOutput(cfg.linear_speed, inp.steering, False, "lane following")
