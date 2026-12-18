"""Free-roaming reactive behaviour (used when there is no lane to follow)."""
from __future__ import annotations

import math
from typing import Optional, Tuple

from robot.config import ControlConfig


class RoamBehavior:
    """Cruise forward; when blocked, rotate in place toward the more open side until clear.

    States: 'cruise' -> 'turning' -> 'cruise'.  A few consecutive clear ticks are required before
    resuming (hysteresis) so the robot does not jitter at the edge of the stop distance.
    """

    def __init__(self, cfg: ControlConfig, clear_ticks: int = 3, side_min_m: float = 0.20):
        self.cfg = cfg
        self.clear_ticks = clear_ticks
        self.side_min_m = side_min_m
        self.state = "cruise"
        self.turn_dir = 1.0              # +1 = turn left (ROS: +w), -1 = right
        self._clear_count = 0

    def reset(self):
        self.state, self._clear_count = "cruise", 0

    @staticmethod
    def _finite(x: float) -> float:
        return x if math.isfinite(x) else 9.9          # inf (open) and nan (no data) -> "far"

    def step(self, front_m: float, left_m: float, right_m: float,
             vision_hit: bool, vision_side: float = 0.0) -> Tuple[float, float, str]:
        """vision_side: +1 if the visually detected obstacle is right of centre, -1 if left, 0 unknown.
        Returns (v m/s, w rad/s, reason)."""
        cfg = self.cfg
        front = self._finite(front_m) if not math.isnan(front_m) else 9.9
        left, right = self._finite(left_m), self._finite(right_m)
        blocked = front < cfg.stop_distance_m or vision_hit

        if self.state == "cruise":
            if blocked:
                if abs(left - right) > 0.05 and min(left, right) < 9.0:
                    self.turn_dir = 1.0 if left > right else -1.0         # toward the more open side
                elif vision_side != 0.0:
                    # obstacle on the right (+1) -> turn left (+w); on the left (-1) -> turn right
                    self.turn_dir = vision_side
                self.state, self._clear_count = "turning", 0
                return 0.0, self.turn_dir * cfg.roam_turn_rad_s, "blocked -> turning"
            # gentle wall/side avoidance while cruising
            w = 0.0
            if left < self.side_min_m and left < right:
                w = -0.5
            elif right < self.side_min_m and right < left:
                w = 0.5
            return cfg.linear_speed_mps, w, "cruising"

        # turning
        if front > cfg.turn_clear_m and not vision_hit:
            self._clear_count += 1
            if self._clear_count >= self.clear_ticks:
                self.state = "cruise"
                return cfg.linear_speed_mps, 0.0, "clear -> cruising"
        else:
            self._clear_count = 0
        return 0.0, self.turn_dir * cfg.roam_turn_rad_s, "turning"
