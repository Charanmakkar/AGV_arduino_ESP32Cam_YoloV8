"""HC-SR04 ultrasonic array (front / left / right) via gpiozero.

WIRING WARNING: HC-SR04 echo is a 5 V signal; Raspberry Pi GPIO is 3.3 V only. Put a voltage
divider (e.g. 1 kOhm series + 2 kOhm to GND) on every ECHO line or you can damage the Pi.
"""
from __future__ import annotations

import math
import time
from typing import Callable, Dict, Optional, Union

from robot.config import UltrasonicConfig


class SonarBase:
    names: tuple = ()

    def read(self) -> Dict[str, float]:
        """Latest distance in metres per sensor.
        math.inf = nothing within range;  math.nan = sensor fault / no data (e.g. unplugged)."""
        raise NotImplementedError

    def close(self) -> None:
        pass


class UltrasonicArray(SonarBase):
    def __init__(self, cfg: UltrasonicConfig):
        from gpiozero import DistanceSensor
        self.cfg = cfg
        self._sensors = {
            # partial=True: never block waiting for the smoothing queue to fill (a disconnected
            # sensor would otherwise freeze the whole control loop). gpiozero already serialises
            # pings between sensors in one process, so they do not hear each other.
            name: DistanceSensor(echo=p.echo, trigger=p.trigger, max_distance=cfg.max_distance_m,
                                 queue_len=5, partial=True)
            for name, p in cfg.sensors.items()
        }
        self.names = tuple(self._sensors)

    def read(self) -> Dict[str, float]:
        out = {}
        for name, s in self._sensors.items():
            d = float(s.distance)                      # metres; 0.0 means "no data yet / faulted"
            if d <= 0.0:
                out[name] = math.nan
            elif d >= self.cfg.max_distance_m - 1e-3:
                out[name] = math.inf
            else:
                out[name] = d
        return out

    def close(self) -> None:
        for s in self._sensors.values():
            s.close()


class MockUltrasonic(SonarBase):
    """Fixed or scripted readings for --mock-hw runs and tests.

    `values` is a dict {name: metres} or a callable t_seconds -> dict.
    """

    def __init__(self, values: Union[Dict[str, float], Callable[[float], Dict[str, float]], None] = None):
        self._values = values if values is not None else {"front": math.inf, "left": math.inf, "right": math.inf}
        self._t0 = time.monotonic()
        self.names = tuple(self._values) if isinstance(self._values, dict) else ("front", "left", "right")

    def read(self) -> Dict[str, float]:
        if callable(self._values):
            return dict(self._values(time.monotonic() - self._t0))
        return dict(self._values)
