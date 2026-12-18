"""Camera sources returning BGR frames for OpenCV.

kinds:  usb         - any V4L2 / UVC webcam (background thread keeps only the LATEST frame,
                      which avoids the classic multi-second lag from OpenCV's frame buffer)
        picamera2   - Raspberry Pi CSI camera (Bookworm / libcamera)
        <file path> - a video file (for testing perception without the robot)
"""
from __future__ import annotations

import os
import threading
import time
from typing import Optional, Tuple

import cv2
import numpy as np

from robot.config import CameraConfig


class CameraBase:
    def read(self) -> Tuple[Optional[np.ndarray], float]:
        """Return (frame_bgr, capture_time_monotonic) or (None, 0.0) if no frame yet."""
        raise NotImplementedError

    def close(self) -> None:
        pass


class UsbCamera(CameraBase):
    def __init__(self, cfg: CameraConfig):
        backend = cv2.CAP_V4L2 if os.name == "posix" and os.uname().sysname == "Linux" else (
            cv2.CAP_DSHOW if os.name == "nt" else cv2.CAP_ANY)
        self.cap = cv2.VideoCapture(cfg.index, backend)
        if not self.cap.isOpened():
            raise RuntimeError(f"Could not open camera index {cfg.index} (try another --camera-index)")
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg.width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg.height)
        self.cap.set(cv2.CAP_PROP_FPS, cfg.fps)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self._frame, self._t = None, 0.0
        self._lock = threading.Lock()
        self._run = True
        threading.Thread(target=self._grab, daemon=True).start()

    def _grab(self):
        while self._run:
            ok, f = self.cap.read()
            if ok:
                with self._lock:
                    self._frame, self._t = f, time.monotonic()
            else:
                time.sleep(0.01)

    def read(self):
        with self._lock:
            return (None, 0.0) if self._frame is None else (self._frame.copy(), self._t)

    def close(self):
        self._run = False
        time.sleep(0.05)
        self.cap.release()


class PiCamera(CameraBase):
    def __init__(self, cfg: CameraConfig):
        from picamera2 import Picamera2  # only available on a Raspberry Pi
        self.cam = Picamera2()
        conf = self.cam.create_preview_configuration(
            main={"size": (cfg.width, cfg.height), "format": "RGB888"})   # numpy order is B,G,R
        self.cam.configure(conf)
        self.cam.start()

    def read(self):
        return self.cam.capture_array(), time.monotonic()

    def close(self):
        self.cam.stop()
        self.cam.close()


class VideoFileCamera(CameraBase):
    def __init__(self, path: str):
        self.cap = cv2.VideoCapture(path)
        if not self.cap.isOpened():
            raise RuntimeError(f"Could not open video file {path}")

    def read(self):
        ok, f = self.cap.read()
        if not ok:                                   # loop the clip
            self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
            ok, f = self.cap.read()
        return (f, time.monotonic()) if ok else (None, 0.0)

    def close(self):
        self.cap.release()


class RotatedCamera(CameraBase):
    """Wrapper for upside-down mounting."""

    def __init__(self, inner: CameraBase):
        self.inner = inner

    def read(self):
        f, t = self.inner.read()
        return (cv2.rotate(f, cv2.ROTATE_180), t) if f is not None else (None, t)

    def close(self):
        self.inner.close()


def open_camera(cfg: CameraConfig) -> CameraBase:
    src = cfg.source
    if src == "usb":
        cam = UsbCamera(cfg)
    elif src == "picamera2":
        cam = PiCamera(cfg)
    else:
        cam = VideoFileCamera(src)
    return RotatedCamera(cam) if cfg.rotate_180 else cam
