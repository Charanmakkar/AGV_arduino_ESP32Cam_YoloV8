"""Lightweight closed-loop simulator - runs anywhere (Windows/macOS/Linux), no ROS or Gazebo.

A unicycle robot drives over a floor with a yellow lane and red box obstacles.
A pinhole camera renders what the robot "sees"; that image goes through the SAME
LaneDetector / PID / ColorObstacleDetector / fusion logic used by the ROS2 nodes,
and the resulting (v, w) command moves the robot. It is NOT a physics simulator -
it exists so you can exercise the whole CV loop on a machine without Gazebo.

World frame: x forward, y left, theta counter-clockwise (ROS convention).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable, List, Optional, Tuple

import cv2
import numpy as np

from agv_vision.fusion_logic import FusionConfig, FusionInputs, decide
from agv_vision.lane_detector import LaneDetector, LaneParams, PID, draw_debug
from agv_vision.obstacle_detector import ColorObstacleDetector, draw_detections, in_path

YELLOW, RED = (0, 255, 255), (0, 0, 255)       # BGR
FLOOR, SKY = (105, 105, 105), (200, 170, 130)


@dataclass
class CameraModel:
    width: int = 640
    height: int = 480
    hfov_deg: float = 90.0
    height_m: float = 0.35        # camera height above the floor
    pitch_deg: float = 15.0       # tilt below the horizon

    def __post_init__(self):
        self.fx = (self.width / 2.0) / math.tan(math.radians(self.hfov_deg) / 2.0)
        self.fy = self.fx
        self.cx, self.cy = self.width / 2.0, self.height / 2.0
        self.pitch = math.radians(self.pitch_deg)

    def project(self, f: float, l: float, z: float) -> Optional[Tuple[float, float]]:
        """Point given as (forward, left, up) relative to the camera ground point."""
        cp, sp = math.cos(self.pitch), math.sin(self.pitch)
        zc = z - self.height_m
        depth = f * cp - zc * sp
        if depth < 0.05:
            return None
        up = f * sp + zc * cp
        return self.cx + self.fx * (-l) / depth, self.cy - self.fy * up / depth

    @property
    def horizon_row(self) -> int:
        return int(self.cy - self.fy * math.tan(self.pitch))


@dataclass
class Obstacle:
    x: float
    y: float
    size: float = 0.3


@dataclass
class World:
    lane_amp: float = 0.25         # lane = amp * sin(2*pi*x/period)  (0 -> straight)
    lane_period: float = 14.0
    lane_width: float = 0.10
    obstacles: List[Obstacle] = field(default_factory=list)

    def lane_y(self, x: float) -> float:
        return self.lane_amp * math.sin(2 * math.pi * x / self.lane_period)

    def lane_slope(self, x: float) -> float:
        return self.lane_amp * 2 * math.pi / self.lane_period * math.cos(2 * math.pi * x / self.lane_period)


@dataclass
class Robot:
    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0

    def step(self, v: float, w: float, dt: float):
        self.x += v * math.cos(self.theta) * dt
        self.y += v * math.sin(self.theta) * dt
        self.theta += w * dt

    def to_robot_frame(self, X: float, Y: float) -> Tuple[float, float]:
        dx, dy = X - self.x, Y - self.y
        c, s = math.cos(self.theta), math.sin(self.theta)
        return dx * c + dy * s, -dx * s + dy * c        # (forward, left)


def render_camera(world: World, robot: Robot, cam: CameraModel, noise: float = 0.0,
                  rng: Optional[np.random.Generator] = None) -> np.ndarray:
    img = np.empty((cam.height, cam.width, 3), np.uint8)
    img[:] = FLOOR
    img[:max(0, cam.horizon_row)] = SKY

    # lane: a ribbon of quads along the lane curve
    xs = np.arange(robot.x - 0.5, robot.x + 8.0, 0.1)
    prev = None
    for X in xs:
        Y = world.lane_y(X)
        slope = world.lane_slope(X)
        n = math.hypot(1.0, slope)
        nx, ny = -slope / n, 1.0 / n
        hw = world.lane_width / 2.0
        edges = []
        for sgn in (+1, -1):
            f, l = robot.to_robot_frame(X + sgn * nx * hw, Y + sgn * ny * hw)
            edges.append(cam.project(f, l, 0.0))
        if prev is not None and None not in edges and None not in prev:
            quad = np.array([prev[0], prev[1], edges[1], edges[0]], np.float32).astype(np.int32)
            cv2.fillConvexPoly(img, quad, YELLOW)
        prev = edges

    # obstacles (cubes), far ones first so near ones occlude them
    for ob in sorted(world.obstacles, key=lambda o: -math.hypot(o.x - robot.x, o.y - robot.y)):
        h = ob.size / 2.0
        pts = []
        for dx in (-h, h):
            for dy in (-h, h):
                for z in (0.0, ob.size):
                    f, l = robot.to_robot_frame(ob.x + dx, ob.y + dy)
                    p = cam.project(f, l, z)
                    if p is not None:
                        pts.append(p)
        if len(pts) == 8:
            hull = cv2.convexHull(np.array(pts, np.float32).astype(np.int32))
            cv2.fillConvexPoly(img, hull, RED)

    if noise > 0:
        rng = rng or np.random.default_rng(0)
        img = np.clip(img.astype(np.float32) + rng.normal(0, noise, img.shape), 0, 255).astype(np.uint8)
    return img


def simulated_range(world: World, robot: Robot, sector_deg: float = 15.0, max_range: float = 3.0) -> float:
    """Crude ultrasonic: nearest obstacle surface inside a forward cone."""
    best = math.inf
    for ob in world.obstacles:
        f, l = robot.to_robot_frame(ob.x, ob.y)
        if f <= 0:
            continue
        if abs(math.degrees(math.atan2(l, f))) <= sector_deg:
            d = max(0.0, math.hypot(f, l) - ob.size * 0.5)
            if d <= max_range:
                best = min(best, d)
    return best


def render_map(world: World, robot: Robot, size: int = 480, span_m: float = 8.0) -> np.ndarray:
    """Top-down view centred on the robot (x to the right, y up)."""
    ppm = size / span_m
    img = np.full((size, size, 3), (235, 235, 235), np.uint8)

    def to_px(X, Y):
        return int(size / 2 + (X - robot.x) * ppm), int(size / 2 - (Y - robot.y) * ppm)

    pts = [to_px(X, world.lane_y(X)) for X in np.arange(robot.x - span_m, robot.x + span_m, 0.1)]
    cv2.polylines(img, [np.array(pts, np.int32)], False, (0, 200, 220), 3)
    for ob in world.obstacles:
        a = to_px(ob.x - ob.size / 2, ob.y + ob.size / 2)
        b = to_px(ob.x + ob.size / 2, ob.y - ob.size / 2)
        cv2.rectangle(img, a, b, RED, -1)
    c = math.cos(robot.theta), math.sin(robot.theta)
    tip = to_px(robot.x + 0.25 * c[0], robot.y + 0.25 * c[1])
    l_ = to_px(robot.x - 0.12 * c[0] - 0.1 * c[1], robot.y - 0.12 * c[1] + 0.1 * c[0])
    r_ = to_px(robot.x - 0.12 * c[0] + 0.1 * c[1], robot.y - 0.12 * c[1] - 0.1 * c[0])
    cv2.fillConvexPoly(img, np.array([tip, l_, r_], np.int32), (160, 60, 0))
    cv2.putText(img, f"x={robot.x:.2f} y={robot.y:.2f}", (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (60, 60, 60), 1)
    return img


@dataclass
class SimResult:
    steps: int
    sim_time_s: float
    distance_m: float
    mean_abs_cte_m: float
    max_abs_cte_m: float
    stopped_for_obstacle: bool
    final_range_to_obstacle_m: float
    collided: bool
    reason: str


def cross_track_error(world: World, robot: Robot) -> float:
    """Approximate distance from the robot to the lane centreline (m)."""
    return abs(robot.y - world.lane_y(robot.x)) / math.hypot(1.0, world.lane_slope(robot.x))


def run_simulation(world: World, robot: Optional[Robot] = None, cam: Optional[CameraModel] = None,
                   duration_s: float = 40.0, dt: float = 0.05, linear_speed: float = 0.2,
                   noise: float = 0.0, on_frame: Optional[Callable[[np.ndarray, np.ndarray, str], bool]] = None,
                   lane_params: Optional[LaneParams] = None) -> SimResult:
    """Run the full perception->decision->motion loop. on_frame(camera_view, map_view, status)
    may return True to abort (e.g. user pressed q)."""
    robot = robot or Robot()
    cam = cam or CameraModel()
    lane = LaneDetector(lane_params or LaneParams())
    pid = PID(kp=1.2, ki=0.0, kd=0.15, out_limit=1.0)
    obst = ColorObstacleDetector()
    cfg = FusionConfig(linear_speed=linear_speed)
    rng = np.random.default_rng(0)

    t, steps, dist = 0.0, 0, 0.0
    ctes: List[float] = []
    stopped_for_obstacle, collided, reason = False, False, "time limit"
    still = 0.0

    while t < duration_s:
        frame = render_camera(world, robot, cam, noise, rng)
        res = lane.detect(frame)
        steer = -pid.update(res.offset_norm, now=t) if res.found else 0.0
        if not res.found:
            pid.reset()
        dets = obst.detect(frame)
        flags = [in_path(d, cam.width, cam.height) for d in dets]
        rng_m = simulated_range(world, robot)

        out = decide(FusionInputs(
            lane_found=res.found, lane_age_s=0.0, steering=steer,
            vision_obstacle=any(flags), vision_age_s=0.0,
            range_min_m=rng_m, range_age_s=0.0), cfg)

        if on_frame is not None:
            view = draw_detections(draw_debug(frame, res), dets, flags)
            cv2.putText(view, f"{out.reason}  v={out.linear:.2f} w={out.angular:+.2f}", (10, cam.height - 12),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
            if on_frame(view, render_map(world, robot, cam.height), out.reason):
                reason = "aborted by user"
                break

        x0, y0 = robot.x, robot.y
        robot.step(out.linear, out.angular, dt)
        dist += math.hypot(robot.x - x0, robot.y - y0)
        ctes.append(cross_track_error(world, robot))
        t += dt
        steps += 1

        if any(math.hypot(o.x - robot.x, o.y - robot.y) < o.size * 0.5 + 0.1 for o in world.obstacles):
            collided, reason = True, "collision"
            break
        if out.obstacle_event:
            stopped_for_obstacle, reason = True, "stopped for obstacle"
            still += dt
            if still >= 1.0:           # held the stop for a second -> scenario done
                break
        elif out.linear == 0.0:
            still += dt
            if still >= 2.0:
                reason = out.reason
                break
        else:
            still = 0.0

    rng_final = simulated_range(world, robot)
    return SimResult(steps, t, dist, float(np.mean(ctes)) if ctes else 0.0,
                     float(np.max(ctes)) if ctes else 0.0, stopped_for_obstacle,
                     rng_final, collided, reason)
