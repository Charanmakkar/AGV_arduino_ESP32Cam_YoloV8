#!/usr/bin/env python3
"""Bring-up checks. Run these IN ORDER before the first drive:

  python tools/hw_check.py ultrasonic      # wave a hand in front of each sensor
  python tools/hw_check.py camera          # shows / saves a frame
  python tools/hw_check.py motors          # LIFT THE ROBOT so the wheels spin freely first!
  python tools/hw_check.py ramp            # finds drive.min_duty (robot on the floor, clear space ahead)
"""
import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import robot  # noqa: F401,E402
from robot.config import default_config_path, load_config  # noqa: E402


def check_ultrasonic(cfg, seconds):
    from robot.ultrasonic import UltrasonicArray
    u = UltrasonicArray(cfg.ultrasonic)
    print("Reading sensors (Ctrl+C to stop). inf = nothing in range, nan = no data (check wiring!)")
    t0 = time.time()
    try:
        while time.time() - t0 < seconds:
            r = u.read()
            print("  ".join(f"{k}={'  inf ' if math.isinf(v) else ('  nan ' if math.isnan(v) else f'{v:5.2f}m')}"
                            for k, v in r.items()), end="\r", flush=True)
            time.sleep(0.15)
    except KeyboardInterrupt:
        pass
    print()
    u.close()


def check_camera(cfg, out):
    import cv2
    from robot.camera import open_camera
    cam = open_camera(cfg.camera)
    frame = None
    t0 = time.time()
    while frame is None and time.time() - t0 < 5:
        frame, _ = cam.read()
        time.sleep(0.05)
    cam.close()
    if frame is None:
        sys.exit("No frame received from the camera.")
    cv2.imwrite(out, frame)
    print(f"Camera OK: {frame.shape[1]}x{frame.shape[0]} frame saved to {out}. Open it and check the view/orientation.")


def check_motors(cfg):
    from robot.motors import L298NMotors
    print("!! Lift the robot so BOTH wheels spin freely in the air, then press Enter.")
    input()
    m = L298NMotors(cfg.drive)
    try:
        for label, (l, r) in (("LEFT wheel FORWARD", (0.7, 0)), ("LEFT wheel BACKWARD", (-0.7, 0)),
                              ("RIGHT wheel FORWARD", (0, 0.7)), ("RIGHT wheel BACKWARD", (0, -0.7))):
            print(f"{label} for 1.5 s ...")
            t_end = time.time() + 1.5
            while time.time() < t_end:   # re-send often: the watchdog stops the wheels if commands stop arriving
                m.drive_raw(l, r)        # same invert_left/invert_right logic as normal driving
                time.sleep(0.1)
            m.stop()
            time.sleep(0.5)
    finally:
        m.close()
    print("If a wheel turned the wrong way, set drive.invert_left / invert_right in config/robot.yaml.\n"
          "If the robot would veer LEFT/RIGHT when told to go straight, check which side is which.")


def check_ramp(cfg):
    from robot.motors import L298NMotors
    print("Robot on the floor with ~1 m clear ahead. Duty rises slowly on BOTH wheels.\n"
          "Press Ctrl+C the moment BOTH wheels are reliably turning - the last duty shown is your min_duty\n"
          "(add ~0.03 margin). Press Enter to start.")
    input()
    m = L298NMotors(cfg.drive)
    duty = 0.10
    try:
        while duty <= 0.9:
            print(f"duty = {duty:.2f}", end="\r", flush=True)
            t_end = time.time() + 0.8
            while time.time() < t_end:
                m.drive_raw(duty, duty)
                time.sleep(0.1)
            duty += 0.02
    except KeyboardInterrupt:
        print(f"\nStopped at duty = {duty:.2f}  ->  set drive.min_duty: {duty:.2f} in config/robot.yaml")
    finally:
        m.stop()
        m.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=["ultrasonic", "camera", "motors", "ramp"])
    ap.add_argument("--config", default=default_config_path())
    ap.add_argument("--seconds", type=float, default=30)
    ap.add_argument("--out", default="camera_check.jpg")
    ap.add_argument("--camera", help="usb | picamera2 | video path")
    ap.add_argument("--camera-index", type=int)
    a = ap.parse_args()
    cfg = load_config(a.config)
    if a.camera:
        cfg.camera.source = a.camera
    if a.camera_index is not None:
        cfg.camera.index = a.camera_index
    {"ultrasonic": lambda: check_ultrasonic(cfg, a.seconds), "camera": lambda: check_camera(cfg, a.out),
     "motors": lambda: check_motors(cfg),
     "ramp": lambda: check_ramp(cfg)}[a.what]()


if __name__ == "__main__":
    main()
