#!/usr/bin/env python3
"""Export a YOLO model to a Raspberry-Pi-friendly format (NCNN or ONNX), then point
obstacle.yolo_weights in config/robot.yaml (or --weights) at the result.

  python tools/export_yolo_for_pi.py --weights yolov8n.pt --format ncnn --imgsz 320
Always benchmark on the Pi itself:  python run_robot.py --perception yolo --mock-hw --camera 0
(the log line prints the achieved loop rate).
"""
import argparse


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", default="yolov8n.pt")
    ap.add_argument("--format", choices=["ncnn", "onnx"], default="ncnn")
    ap.add_argument("--imgsz", type=int, default=320)
    a = ap.parse_args()
    from ultralytics import YOLO
    out = YOLO(a.weights).export(format=a.format, imgsz=a.imgsz)
    print("exported to:", out)


if __name__ == "__main__":
    main()
