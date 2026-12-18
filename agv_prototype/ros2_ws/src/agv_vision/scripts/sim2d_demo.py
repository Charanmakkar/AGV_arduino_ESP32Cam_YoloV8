#!/usr/bin/env python3
"""Closed-loop CV demo with NO ROS / Gazebo - runs on Windows, macOS and Linux.

Left window : what the robot's camera sees (lane + obstacle detections, decision)
Right window: top-down map of the robot, lane and obstacles

Examples
--------
  python scripts/sim2d_demo.py                          # curved lane, one obstacle on the lane
  python scripts/sim2d_demo.py --curve 0                # straight lane
  python scripts/sim2d_demo.py --obstacles 4:0,7:0.3    # "x:y_offset_from_lane" list
  python scripts/sim2d_demo.py --noise 10 --start-offset 0.3
  python scripts/sim2d_demo.py --headless               # no window, prints metrics only
  python scripts/sim2d_demo.py --record run.mp4         # save the video
Keys: q = quit.
"""
import argparse
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from agv_vision.sim2d import Obstacle, Robot, World, run_simulation  # noqa: E402


def parse_obstacles(spec, world):
    obs = []
    if spec.strip().lower() in ("", "none"):
        return obs
    for item in spec.split(","):
        x_s, _, off_s = item.partition(":")
        x = float(x_s)
        off = float(off_s) if off_s else 0.0
        obs.append(Obstacle(x, world.lane_y(x) + off))
    return obs


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--curve", type=float, default=0.25, help="lane sine amplitude in m (0 = straight)")
    ap.add_argument("--obstacles", default="5:0", help='"x:offset,x:offset" or "none"')
    ap.add_argument("--start-offset", type=float, default=0.25, help="initial lateral error in m")
    ap.add_argument("--speed", type=float, default=0.2, help="forward speed in m/s")
    ap.add_argument("--duration", type=float, default=60.0, help="max simulated seconds")
    ap.add_argument("--noise", type=float, default=0.0, help="camera pixel noise (std-dev, 0-20 is sensible)")
    ap.add_argument("--headless", action="store_true", help="no windows; print metrics only")
    ap.add_argument("--record", help="write the side-by-side view to this .mp4 file")
    ap.add_argument("--fps", type=int, default=20, help="display / video frame rate")
    args = ap.parse_args()

    world = World(lane_amp=args.curve)
    world.obstacles = parse_obstacles(args.obstacles, world)
    robot = Robot(0.0, world.lane_y(0.0) + args.start_offset, 0.0)

    writer = None
    state = {"n": 0}

    def on_frame(cam_view, map_view, status):
        nonlocal writer
        combo = np.hstack([cam_view, map_view])
        if args.record:
            if writer is None:
                writer = cv2.VideoWriter(args.record, cv2.VideoWriter_fourcc(*"mp4v"), args.fps,
                                         (combo.shape[1], combo.shape[0]))
            writer.write(combo)
        if not args.headless:
            cv2.imshow("agv_vision sim2d (q to quit)", combo)
            if (cv2.waitKey(int(1000 / args.fps)) & 0xFF) == ord("q"):
                return True
        state["n"] += 1
        return False

    need_frames = (not args.headless) or bool(args.record)
    res = run_simulation(world, robot, duration_s=args.duration, linear_speed=args.speed,
                         noise=args.noise, on_frame=on_frame if need_frames else None)
    if writer:
        writer.release()
        print("video saved to", args.record)
    cv2.destroyAllWindows()

    print("\n--- simulation result ---")
    print(f"outcome              : {res.reason}")
    print(f"simulated time       : {res.sim_time_s:.1f} s   distance: {res.distance_m:.2f} m")
    print(f"cross-track error    : mean {res.mean_abs_cte_m * 100:.1f} cm, max {res.max_abs_cte_m * 100:.1f} cm")
    if world.obstacles:
        print(f"stopped for obstacle : {res.stopped_for_obstacle}   collided: {res.collided}")
        if np.isfinite(res.final_range_to_obstacle_m):
            print(f"final gap to obstacle: {res.final_range_to_obstacle_m:.2f} m")


if __name__ == "__main__":
    main()
