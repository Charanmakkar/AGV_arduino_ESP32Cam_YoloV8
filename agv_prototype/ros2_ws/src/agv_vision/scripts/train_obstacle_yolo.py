#!/usr/bin/env python3
"""Fine-tune YOLOv8n on obstacle images captured from the Gazebo camera.

Dataset layout (YOLO format):
  dataset/images/{train,val}/*.png
  dataset/labels/{train,val}/*.txt      # "class cx cy w h" normalised, one line per box
  dataset/data.yaml:
      path: dataset
      train: images/train
      val: images/val
      names: {0: obstacle}

Usage:
  python scripts/train_obstacle_yolo.py --data dataset/data.yaml --epochs 50
Trains on Apple GPU (mps) automatically when available, then exports ONNX for the Raspberry Pi.
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from agv_vision.obstacle_detector import pick_device  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True)
    ap.add_argument("--weights", default="yolov8n.pt")
    ap.add_argument("--epochs", type=int, default=50)
    ap.add_argument("--imgsz", type=int, default=320)
    ap.add_argument("--device", default="auto")
    args = ap.parse_args()

    from ultralytics import YOLO
    device = pick_device(args.device)
    print("training on", device)
    model = YOLO(args.weights)
    model.train(data=args.data, epochs=args.epochs, imgsz=args.imgsz, device=device, batch=16)
    print("metrics:", model.val())
    print("exported:", model.export(format="onnx", imgsz=args.imgsz))   # Pi-friendly format


if __name__ == "__main__":
    main()
