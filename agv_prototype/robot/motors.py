"""Differential-drive motor control for an L298N (2 driven wheels + passive caster).

Public API:  motors.drive(v_mps, w_rad_s)   motors.stop()   motors.close()

* Open-loop: speed -> PWM duty via a measured `max_speed_mps` and a dead-band `min_duty`.
  (Add wheel encoders + a speed PID later for accurate speed.)
* Watchdog: if drive() is not called again within `cmd_timeout_s` the wheels stop, so a crashed
  or frozen program cannot leave the robot driving.
"""
from __future__ import annotations

import threading
import time
from typing import Tuple

from robot.config import DriveConfig


def _speed_to_duty(speed_frac: float, min_duty: float, max_duty: float) -> float:
    """Map a wheel speed fraction in [-1, 1] to a signed duty, skipping the motor dead-band."""
    s = max(-1.0, min(1.0, speed_frac))
    if abs(s) < 1e-3:
        return 0.0
    duty = min_duty + (max_duty - min_duty) * abs(s)
    return duty if s > 0 else -duty


def wheel_duties(v: float, w: float, cfg: DriveConfig) -> Tuple[float, float]:
    """(v m/s, w rad/s, +w = turn left) -> (left_duty, right_duty), each in [-max_duty, max_duty].

    Wheel speeds: v_left = v - w*L/2, v_right = v + w*L/2.  If one wheel would exceed the
    maximum speed, both are scaled down together so the turning radius is preserved.
    """
    half = cfg.wheel_base_m / 2.0
    vl, vr = v - w * half, v + w * half
    peak = max(abs(vl), abs(vr)) / cfg.max_speed_mps
    if peak > 1.0:
        vl, vr = vl / peak, vr / peak
    dl = _speed_to_duty(vl / cfg.max_speed_mps, cfg.min_duty, cfg.max_duty)
    dr = _speed_to_duty(vr / cfg.max_speed_mps, cfg.min_duty, cfg.max_duty)
    return dl, dr


class MotorBase:
    def __init__(self, cfg: DriveConfig):
        self.cfg = cfg
        self.last_duties: Tuple[float, float] = (0.0, 0.0)
        self._last_cmd_t = time.monotonic()
        self._closed = False
        self._lock = threading.Lock()
        self._wd = threading.Thread(target=self._watchdog, daemon=True)
        self._wd.start()

    # --- to be implemented by subclasses ---------------------------------
    def _apply(self, left: float, right: float) -> None:
        raise NotImplementedError

    # --- public API ------------------------------------------------------
    def drive(self, v: float, w: float) -> Tuple[float, float]:
        left, right = wheel_duties(v, w, self.cfg)
        with self._lock:
            self._last_cmd_t = time.monotonic()
            self._set(left, right)
        return left, right

    def drive_raw(self, left_duty: float, right_duty: float) -> None:
        """Set wheel duties directly (-1..1), bypassing kinematics. For wiring checks only."""
        with self._lock:
            self._last_cmd_t = time.monotonic()
            self._set(left_duty, right_duty)

    def stop(self) -> None:
        with self._lock:
            self._set(0.0, 0.0)

    def close(self) -> None:
        self._closed = True
        self.stop()

    # --- internals -------------------------------------------------------
    def _set(self, left: float, right: float) -> None:
        if self.cfg.invert_left:
            left = -left
        if self.cfg.invert_right:
            right = -right
        self.last_duties = (left, right)
        self._apply(left, right)

    def _watchdog(self) -> None:
        while not self._closed:
            time.sleep(0.05)
            with self._lock:
                if (time.monotonic() - self._last_cmd_t > self.cfg.cmd_timeout_s
                        and self.last_duties != (0.0, 0.0)):
                    self._set(0.0, 0.0)


class MockMotors(MotorBase):
    """No hardware: records what would have been applied (used by --mock-hw and the tests)."""

    def __init__(self, cfg: DriveConfig, verbose: bool = False):
        self.verbose = verbose
        self.history = []
        super().__init__(cfg)

    def _apply(self, left: float, right: float) -> None:
        self.history.append((time.monotonic(), left, right))
        if self.verbose:
            print(f"[motors] left={left:+.2f} right={right:+.2f}")


class L298NMotors(MotorBase):
    """Real motors via gpiozero. PWM is applied on the IN pins; ENA/ENB are held high."""

    def __init__(self, cfg: DriveConfig):
        from gpiozero import Motor  # imported lazily so the package imports on any OS
        p = cfg
        self._left = Motor(forward=p.left.in1, backward=p.left.in2, enable=p.left.enable, pwm=True)
        self._right = Motor(forward=p.right.in1, backward=p.right.in2, enable=p.right.enable, pwm=True)
        super().__init__(cfg)

    def _apply(self, left: float, right: float) -> None:
        for motor, duty in ((self._left, left), (self._right, right)):
            if duty > 0:
                motor.forward(min(1.0, duty))
            elif duty < 0:
                motor.backward(min(1.0, -duty))
            else:
                motor.stop()

    def close(self) -> None:
        super().close()
        self._left.close()
        self._right.close()
