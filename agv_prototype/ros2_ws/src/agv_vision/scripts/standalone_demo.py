#!/usr/bin/env python3
"""Run the CV pipeline WITHOUT ROS - works natively on macOS (Apple Silicon).

Use it to develop and tune lane / obstacle detection on a webcam, a video file
or a single image (e.g. a screenshot of the Gazebo camera) before moving into ROS2.

Examples
--------
  python scripts/standalone_demo.py --source 0                       # webcam, colour obstacles
  python scripts/standalone_demo.py --source track.mp4 --obstacles yolo
  python scripts/standalone_demo.py --source frame.png --save out.png
Keys: q = quit, space = pause.
"""
import argparse
import os
import sys
import time

import cv2

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from agv_vision.lane_detector import LaneDetector, LaneParams, PID, draw_debug  # noqa: E402
from agv_vision.obstacle_detector import (  # noqa: E402
    ColorObstacleDetector, YoloObstacleDetector, draw_detections, in_path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--source", default="0", help="webcam index, video path or image path")
    ap.add_argument("--obstacles", choices=["none", "color", "yolo", "both"], default="color")
    ap.add_argument("--weights", default="yolov8n.pt")
    ap.add_argument("--device", default="auto", help="auto | cpu | mps | cuda:0")
    ap.add_argument("--save", help="write the annotated result here (images only)")
    args = ap.parse_args()

    src = int(args.source) if args.source.isdigit() else args.source
    is_image = isinstance(src, str) and src.lower().endswith((".png", ".jpg", ".jpeg", ".bmp"))

    lane = LaneDetector(LaneParams())
    pid = PID(kp=1.2, ki=0.0, kd=0.15)
    obstacle_dets = []
    if args.obstacles in ("color", "both"):
        obstacle_dets.append(ColorObstacleDetector())
    if args.obstacles in ("yolo", "both"):
        obstacle_dets.append(YoloObstacleDetector(args.weights, device=args.device))

    def process(frame):
        t0 = time.perf_counter()
        res = lane.detect(frame)
        steer = -pid.update(res.offset_norm) if res.found else 0.0
        dets = [d for det in obstacle_dets for d in det.detect(frame)]
        h, w = frame.shape[:2]
        flags = [in_path(d, w, h) for d in dets]
        out = draw_detections(draw_debug(frame, res), dets, flags)
        ms = (time.perf_counter() - t0) * 1000
        status = "STOP (obstacle)" if any(flags) else ("LANE LOST" if not res.found else "GO")
        cv2.putText(out, f"{status} steer={steer:+.2f} {ms:.0f} ms", (10, h - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        return out

    if is_image:
        frame = cv2.imread(args.source)
        if frame is None:
            sys.exit(f"Could not read {args.source}")
        out = process(frame)
        if args.save:
            cv2.imwrite(args.save, out)
            print("saved", args.save)
        else:
            cv2.imshow("agv_vision", out)
            cv2.waitKey(0)
        return

    # On Windows, the DirectShow backend opens webcams reliably and much faster.
    if isinstance(src, int) and os.name == "nt":
        cap = cv2.VideoCapture(src, cv2.CAP_DSHOW)
    else:
        cap = cv2.VideoCapture(src)
    if not cap.isOpened():
        sys.exit(f"Could not open source {args.source} (try --source 1 for a second camera)")
    paused = False
    while True:
        if not paused:
            ok, frame = cap.read()
            if not ok:
                break
            cv2.imshow("agv_vision", process(frame))
        k = cv2.waitKey(1) & 0xFF
        if k == ord("q"):
            break
        if k == ord(" "):
            paused = not paused
    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
