#!/usr/bin/env python3
"""Run the robot.  One program, several options (see README):

  Option 0  ultrasonic only (no camera) :  python run_robot.py --mode roam --perception none
  Option 1  classical CV lane following :  python run_robot.py --mode lane --perception cv
  Option 2  YOLO obstacle detection     :  python run_robot.py --mode roam --perception yolo
                                           python run_robot.py --mode lane --perception yolo
  Option 3  both detectors              :  python run_robot.py --mode lane --perception both
  (Option 4 = ROS2, see ros2_ws/)

Try everything WITHOUT driving using --mock-hw (fake motors + fake ultrasonic, real camera):
  python run_robot.py --mock-hw --camera 0 --show --perception cv --mode lane
"""
import argparse
import math
import os
import signal
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import robot  # noqa: F401,E402  (sets up the shared perception import path)
from robot.config import default_config_path, load_config  # noqa: E402
from robot.controller import RobotController  # noqa: E402
from robot.motors import L298NMotors, MockMotors  # noqa: E402
from robot.telemetry import make_telemetry  # noqa: E402
from robot.ultrasonic import MockUltrasonic, UltrasonicArray  # noqa: E402


def parse_args():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=default_config_path(), help="path to robot.yaml")
    ap.add_argument("--mode", choices=["lane", "roam"], default="lane")
    ap.add_argument("--perception", choices=["none", "cv", "yolo", "both"], default="cv",
                    help="camera obstacle detector (lane mode always uses the classical lane detector)")
    ap.add_argument("--camera", help="usb | picamera2 | path to a video file (overrides config)")
    ap.add_argument("--camera-index", type=int, help="USB camera index (overrides config)")
    ap.add_argument("--weights", help="YOLO weights: .pt / .onnx / *_ncnn_model folder (overrides config)")
    ap.add_argument("--device", default="auto", help="YOLO device: auto | cpu | cuda:0 | mps")
    ap.add_argument("--speed", type=float, help="cruise speed in m/s (overrides config; start low!)")
    ap.add_argument("--hz", type=float, help="control-loop rate (overrides config)")
    ap.add_argument("--show", action="store_true", help="show debug window (needs a display)")
    ap.add_argument("--no-sonar", action="store_true", help="run without ultrasonic sensors (NOT recommended)")
    ap.add_argument("--mock-hw", action="store_true", help="fake motors + fake ultrasonic; nothing will move")
    ap.add_argument("--mock-front", type=float, default=math.inf, help="with --mock-hw: fake front distance (m)")
    ap.add_argument("--no-countdown", action="store_true", help="skip the 3-second start countdown")
    return ap.parse_args()


def main():
    args = parse_args()
    cfg = load_config(args.config)
    if args.camera:
        cfg.camera.source = args.camera
    if args.camera_index is not None:
        cfg.camera.index = args.camera_index
    if args.weights:
        cfg.obstacle.yolo_weights = args.weights
    if args.speed is not None:
        cfg.control.linear_speed_mps = args.speed
    if args.hz is not None:
        cfg.control.hz = args.hz

    camera = motors = sonar = telemetry = None
    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    try:
        if args.mock_hw:
            motors = MockMotors(cfg.drive, verbose=False)
            sonar = MockUltrasonic({"front": args.mock_front, "left": math.inf, "right": math.inf})
        else:
            motors = L298NMotors(cfg.drive)
            sonar = None if args.no_sonar else UltrasonicArray(cfg.ultrasonic)
        if sonar is None:
            print("WARNING: running WITHOUT ultrasonic sensors - the camera is the only obstacle protection.")

        if args.mode == "lane" or args.perception != "none":
            from robot.camera import open_camera
            camera = open_camera(cfg.camera)

        telemetry = make_telemetry(cfg.telemetry)
        try:
            ctrl = RobotController(cfg, camera, motors, sonar, mode=args.mode, perception=args.perception,
                                   telemetry=telemetry, show=args.show, device=args.device)
        except ImportError as e:
            sys.exit(f"Missing dependency: {e}.  For YOLO run:  pip install ultralytics   (see README)")

        print(f"mode={args.mode} perception={args.perception} speed={cfg.control.linear_speed_mps} m/s "
              f"stop_distance={cfg.control.stop_distance_m} m  {'(MOCK HARDWARE)' if args.mock_hw else ''}")
        if not args.mock_hw and not args.no_countdown:
            print("Robot will start moving in 3 s. Keep a hand near the power switch. Ctrl+C stops it.")
            for i in (3, 2, 1):
                print(i, flush=True)
                time.sleep(1)
        ctrl.run(stop)
    except KeyboardInterrupt:
        print("\nstopped by user")
    finally:
        for name, obj in (("motors", motors), ("camera", camera), ("sonar", sonar), ("telemetry", telemetry)):
            try:
                if obj is not None:
                    if name == "motors":
                        obj.stop()
                    obj.close()
            except Exception as e:                                # never let cleanup hide the real error
                print(f"cleanup {name}: {e}")
        try:
            import cv2
            cv2.destroyAllWindows()
        except Exception:
            pass


if __name__ == "__main__":
    main()
