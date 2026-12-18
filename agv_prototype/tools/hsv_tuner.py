#!/usr/bin/env python3
"""Find the HSV range of your lane tape with sliders, on a live camera, a video, or an image.

  python tools/hsv_tuner.py --source 0
  python tools/hsv_tuner.py --source floor_photo.jpg
Adjust until ONLY the tape is white in the 'mask' window, then press 'p' to print the values and
paste them into config/robot.yaml (lane.hsv_lower / lane.hsv_upper). 'q' quits. Needs a display.
"""
import argparse
import sys

import cv2
import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--source", default="0")
    a = ap.parse_args()
    src = int(a.source) if a.source.isdigit() else a.source
    is_img = isinstance(src, str) and src.lower().endswith((".png", ".jpg", ".jpeg", ".bmp"))
    cap = None if is_img else cv2.VideoCapture(src)
    img = cv2.imread(src) if is_img else None
    if is_img and img is None:
        sys.exit(f"cannot read {src}")
    if cap is not None and not cap.isOpened():
        sys.exit(f"cannot open {src}")

    cv2.namedWindow("controls")
    for name, init, mx in (("H low", 20, 179), ("S low", 100, 255), ("V low", 100, 255),
                           ("H high", 35, 179), ("S high", 255, 255), ("V high", 255, 255)):
        cv2.createTrackbar(name, "controls", init, mx, lambda _: None)

    while True:
        if is_img:
            frame = img.copy()
        else:
            ok, frame = cap.read()
            if not ok:
                break
        v = [cv2.getTrackbarPos(n, "controls") for n in ("H low", "S low", "V low", "H high", "S high", "V high")]
        mask = cv2.inRange(cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV),
                           np.array(v[:3], np.uint8), np.array(v[3:], np.uint8))
        cv2.imshow("camera", frame)
        cv2.imshow("mask", mask)
        k = cv2.waitKey(30) & 0xFF
        if k == ord("p"):
            print(f"lane:\n  hsv_lower: {v[:3]}\n  hsv_upper: {v[3:]}")
        if k == ord("q"):
            break
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
