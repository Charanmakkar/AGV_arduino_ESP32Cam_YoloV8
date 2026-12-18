"""Unit tests - run with:  python -m unittest discover -s tests -v   (no ROS needed)."""
import os
import sys
import unittest

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from agv_vision.fusion_logic import FusionConfig, FusionInputs, decide  # noqa: E402
from agv_vision.lane_detector import LaneDetector, PID  # noqa: E402
from agv_vision.obstacle_detector import ColorObstacleDetector, Detection, in_path  # noqa: E402

W, H = 640, 480
YELLOW, RED, GREY = (0, 255, 255), (0, 0, 255), (90, 90, 90)   # BGR


def lane_frame(x_bottom, x_top=None, thickness=14):
    """Grey floor with one yellow lane line running from the bottom up toward the horizon."""
    img = np.full((H, W, 3), GREY, np.uint8)
    x_top = x_bottom if x_top is None else x_top
    cv2.line(img, (x_bottom, H - 1), (x_top, int(H * 0.5)), YELLOW, thickness)
    return img


class TestLane(unittest.TestCase):
    def setUp(self):
        self.det = LaneDetector()

    def test_centered_lane_gives_near_zero_offset(self):
        r = self.det.detect(lane_frame(W // 2))
        self.assertTrue(r.found)
        self.assertLess(abs(r.offset_norm), 0.05)

    def test_lane_right_gives_positive_offset(self):
        r = self.det.detect(lane_frame(500, 420))
        self.assertTrue(r.found)
        self.assertGreater(r.offset_norm, 0.3)

    def test_lane_left_gives_negative_offset(self):
        r = self.det.detect(lane_frame(140, 220))
        self.assertTrue(r.found)
        self.assertLess(r.offset_norm, -0.3)

    def test_handles_both_hough_output_shapes(self):
        """Some OpenCV versions return HoughLinesP as (N,4) instead of (N,1,4)."""
        real = cv2.HoughLinesP
        frame = lane_frame(W // 2)
        try:
            cv2.HoughLinesP = lambda *a, **k: (lambda r: None if r is None else r.reshape(-1, 4))(real(*a, **k))
            flat = self.det.detect(frame)
        finally:
            cv2.HoughLinesP = real
        normal = self.det.detect(frame)
        self.assertTrue(flat.found and normal.found)
        self.assertAlmostEqual(flat.offset_norm, normal.offset_norm, places=6)

    def test_no_lane_reports_lost(self):
        r = self.det.detect(np.full((H, W, 3), GREY, np.uint8))
        self.assertFalse(r.found)


class TestPID(unittest.TestCase):
    def test_output_is_clamped_and_signed(self):
        pid = PID(kp=5.0, ki=0.0, kd=0.0, out_limit=1.0)
        self.assertEqual(pid.update(0.9, now=0.0), 1.0)
        self.assertEqual(pid.update(-0.9, now=0.1), -1.0)


class TestObstacle(unittest.TestCase):
    def frame_with_box(self, x1, y1, x2, y2):
        img = np.full((H, W, 3), GREY, np.uint8)
        cv2.rectangle(img, (x1, y1), (x2, y2), RED, -1)
        return img

    def test_color_detector_finds_red_box(self):
        dets = ColorObstacleDetector().detect(self.frame_with_box(280, 300, 360, 420))
        self.assertEqual(len(dets), 1)
        d = dets[0]
        self.assertTrue(270 <= d.x1 <= 290 and 350 <= d.x2 <= 370)

    def test_small_blob_ignored(self):
        self.assertEqual(ColorObstacleDetector().detect(self.frame_with_box(10, 10, 20, 20)), [])

    def test_in_path_logic(self):
        centre_close = Detection(280, 300, 360, 440, "obstacle", 0.9)
        centre_far = Detection(280, 200, 360, 240, "obstacle", 0.9)
        side_close = Detection(10, 300, 80, 440, "obstacle", 0.9)
        self.assertTrue(in_path(centre_close, W, H))
        self.assertFalse(in_path(centre_far, W, H))     # too high in frame -> far away
        self.assertFalse(in_path(side_close, W, H))     # outside the corridor


class TestFusion(unittest.TestCase):
    cfg = FusionConfig(linear_speed=0.2, stop_distance_m=0.5)

    def inputs(self, **kw):
        base = dict(lane_found=True, lane_age_s=0.05, steering=0.3, vision_obstacle=False,
                    vision_age_s=0.05, range_min_m=float("inf"), range_age_s=0.05)
        base.update(kw)
        return FusionInputs(**base)

    def test_follows_lane_when_clear(self):
        o = decide(self.inputs(), self.cfg)
        self.assertEqual((o.linear, o.angular, o.obstacle_event), (0.2, 0.3, False))

    def test_vision_obstacle_stops(self):
        o = decide(self.inputs(vision_obstacle=True), self.cfg)
        self.assertEqual((o.linear, o.angular, o.obstacle_event), (0.0, 0.0, True))

    def test_range_obstacle_stops(self):
        self.assertTrue(decide(self.inputs(range_min_m=0.3), self.cfg).obstacle_event)

    def test_lane_lost_stops(self):
        o = decide(self.inputs(lane_found=False), self.cfg)
        self.assertEqual(o.linear, 0.0)
        self.assertFalse(o.obstacle_event)

    def test_stale_vision_stops(self):
        self.assertEqual(decide(self.inputs(vision_age_s=2.0), self.cfg).linear, 0.0)

    def test_rotate_behavior(self):
        cfg = FusionConfig(avoid_behavior="rotate", avoid_turn_speed=0.6)
        o = decide(self.inputs(vision_obstacle=True), cfg)
        self.assertEqual((o.linear, o.angular), (0.0, 0.6))


if __name__ == "__main__":
    unittest.main()
