"""Closed-loop tests - run with:  python -m unittest discover -s tests -v   (no ROS needed)."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from agv_vision.sim2d import Obstacle, Robot, World, run_simulation  # noqa: E402


class TestClosedLoop(unittest.TestCase):
    def test_converges_to_straight_lane(self):
        w = World(lane_amp=0.0)
        r = run_simulation(w, Robot(0.0, 0.25, 0.0), duration_s=30)
        self.assertLess(r.mean_abs_cte_m, 0.05)
        self.assertGreater(r.distance_m, 5.0)

    def test_follows_curved_lane(self):
        w = World(lane_amp=0.25)
        r = run_simulation(w, Robot(0.0, 0.0, 0.0), duration_s=30)
        self.assertLess(r.mean_abs_cte_m, 0.06)
        self.assertFalse(r.collided)

    def test_stops_before_obstacle_on_lane(self):
        w = World(lane_amp=0.25)
        w.obstacles = [Obstacle(4.0, w.lane_y(4.0))]
        r = run_simulation(w, Robot(0.0, 0.0, 0.0), duration_s=60)
        self.assertTrue(r.stopped_for_obstacle)
        self.assertFalse(r.collided)
        self.assertGreater(r.final_range_to_obstacle_m, 0.2)

    def test_ignores_obstacle_far_to_the_side(self):
        w = World(lane_amp=0.0)
        w.obstacles = [Obstacle(3.0, 1.2)]
        r = run_simulation(w, Robot(0.0, 0.0, 0.0), duration_s=20)
        self.assertFalse(r.stopped_for_obstacle)
        self.assertGreater(r.distance_m, 3.0)

    def test_robust_to_image_noise(self):
        w = World(lane_amp=0.0)
        r = run_simulation(w, Robot(0.0, 0.2, 0.0), duration_s=30, noise=8.0)
        self.assertLess(r.mean_abs_cte_m, 0.08)


if __name__ == "__main__":
    unittest.main()
