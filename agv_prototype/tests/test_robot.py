"""Run with:  python -m unittest discover -s tests -v     (no hardware, no ROS needed)."""
import json
import math
import os
import sys
import threading
import time
import unittest
import warnings

import cv2
import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, ROOT)
import robot  # noqa: E402,F401
from robot.behaviors import RoamBehavior  # noqa: E402
from robot.config import (ControlConfig, DriveConfig, RobotConfig, SonarPins, UltrasonicConfig,  # noqa: E402
                          default_config_path, load_config)
from robot.controller import RobotController  # noqa: E402
from robot.motors import MockMotors, wheel_duties  # noqa: E402
from robot.telemetry import MqttTelemetry  # noqa: E402
from robot.ultrasonic import MockUltrasonic  # noqa: E402

W, H = 640, 480
YELLOW, RED, GREY = (0, 255, 255), (0, 0, 255), (90, 90, 90)


# ----------------------------------------------------------------------------- helpers
def lane_frame(x_bottom, x_top=None, obstacle=None):
    img = np.full((H, W, 3), GREY, np.uint8)
    x_top = x_bottom if x_top is None else x_top
    cv2.line(img, (x_bottom, H - 1), (x_top, int(H * 0.5)), YELLOW, 14)
    if obstacle:
        cv2.rectangle(img, obstacle[0], obstacle[1], RED, -1)
    return img


class FakeCamera:
    def __init__(self, frame, age=0.0):
        self.frame, self.age = frame, age

    def read(self):
        return (None, 0.0) if self.frame is None else (self.frame.copy(), time.monotonic() - self.age)

    def close(self):
        pass


def make_ctrl(frame=None, front=math.inf, left=math.inf, right=math.inf, mode="lane", perception="cv",
              cam_age=0.0, cfg=None):
    cfg = cfg or RobotConfig()
    cam = FakeCamera(frame, cam_age) if frame is not None or mode == "lane" else None
    motors = MockMotors(cfg.drive)
    sonar = MockUltrasonic({"front": front, "left": left, "right": right})
    ctrl = RobotController(cfg, cam, motors, sonar, mode=mode, perception=perception)
    return ctrl, motors


# ----------------------------------------------------------------------------- kinematics / motors
class TestWheelDuties(unittest.TestCase):
    cfg = DriveConfig(wheel_base_m=0.15, max_speed_mps=0.30, min_duty=0.35, max_duty=1.0)

    def test_stop_is_zero(self):
        self.assertEqual(wheel_duties(0, 0, self.cfg), (0.0, 0.0))

    def test_straight_is_symmetric_and_above_deadband(self):
        l, r = wheel_duties(0.15, 0, self.cfg)
        self.assertAlmostEqual(l, r)
        self.assertAlmostEqual(l, 0.35 + 0.65 * 0.5)

    def test_positive_w_turns_left(self):                  # right wheel faster than left
        l, r = wheel_duties(0.15, 0.8, self.cfg)
        self.assertGreater(r, l)

    def test_spin_in_place_wheels_opposite(self):
        l, r = wheel_duties(0, 0.9, self.cfg)
        self.assertLess(l, 0)
        self.assertGreater(r, 0)
        self.assertAlmostEqual(l, -r)

    def test_saturation_preserves_turn_ratio_and_caps_duty(self):
        l, r = wheel_duties(0.4, 1.5, self.cfg)
        self.assertLessEqual(max(abs(l), abs(r)), 1.0 + 1e-9)
        self.assertGreater(r, l)

    def test_reverse(self):
        l, r = wheel_duties(-0.15, 0, self.cfg)
        self.assertTrue(l < 0 and r < 0)

    def test_duty_is_monotonic_in_speed(self):
        duties = [wheel_duties(v, 0, self.cfg)[0] for v in np.linspace(0.01, 0.3, 12)]
        self.assertEqual(duties, sorted(duties))


class TestMockMotors(unittest.TestCase):
    def test_invert_flags(self):
        cfg = DriveConfig(invert_left=True)
        m = MockMotors(cfg)
        m.drive(0.15, 0)
        l, r = m.last_duties
        self.assertLess(l, 0)
        self.assertGreater(r, 0)
        m.close()

    def test_watchdog_stops_wheels_when_commands_stop(self):
        m = MockMotors(DriveConfig(cmd_timeout_s=0.2))
        m.drive(0.15, 0)
        self.assertNotEqual(m.last_duties, (0.0, 0.0))
        time.sleep(0.5)
        self.assertEqual(m.last_duties, (0.0, 0.0))
        m.close()

    def test_keeps_driving_while_commands_keep_coming(self):
        m = MockMotors(DriveConfig(cmd_timeout_s=0.2))
        for _ in range(8):
            m.drive(0.15, 0)
            time.sleep(0.05)
        self.assertNotEqual(m.last_duties, (0.0, 0.0))
        m.close()


# ----------------------------------------------------------------------------- config
class TestConfig(unittest.TestCase):
    def test_shipped_yaml_loads(self):
        cfg = load_config(default_config_path())
        self.assertEqual(set(cfg.ultrasonic.sensors), {"front", "left", "right"})
        self.assertEqual(cfg.drive.left.enable, 12)
        self.assertEqual(cfg.camera.process_width, 320)

    def test_unknown_key_is_rejected(self):
        import tempfile
        with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as f:
            f.write("drive:\n  wheel_basee_m: 0.2\n")
        with self.assertRaises(KeyError):
            load_config(f.name)
        os.unlink(f.name)

    def test_partial_override_keeps_other_defaults(self):
        import tempfile
        with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as f:
            f.write("control:\n  linear_speed_mps: 0.1\nultrasonic:\n  sensors:\n    front: {trigger: 1, echo: 2}\n")
        cfg = load_config(f.name)
        os.unlink(f.name)
        self.assertEqual(cfg.control.linear_speed_mps, 0.1)
        self.assertEqual(cfg.control.stop_distance_m, ControlConfig().stop_distance_m)
        self.assertEqual(list(cfg.ultrasonic.sensors), ["front"])


# ----------------------------------------------------------------------------- roam behaviour
class TestRoam(unittest.TestCase):
    def setUp(self):
        self.b = RoamBehavior(ControlConfig(stop_distance_m=0.3, turn_clear_m=0.45, linear_speed_mps=0.15,
                                            roam_turn_rad_s=0.9))

    def test_cruises_when_clear(self):
        v, w, _ = self.b.step(math.inf, math.inf, math.inf, False)
        self.assertEqual((v, w), (0.15, 0.0))

    def test_blocked_turns_toward_open_side(self):
        v, w, _ = self.b.step(0.2, 1.5, 0.3, False)          # left is more open
        self.assertEqual(v, 0.0)
        self.assertGreater(w, 0)
        b2 = RoamBehavior(ControlConfig())
        _, w2, _ = b2.step(0.2, 0.3, 1.5, False)             # right is more open
        self.assertLess(w2, 0)

    def test_vision_only_turns_away_from_obstacle(self):
        _, w, _ = self.b.step(math.inf, math.inf, math.inf, True, vision_side=+1.0)   # obstacle on the right
        self.assertGreater(w, 0)                                                      # -> turn left

    def test_hysteresis_requires_consecutive_clear_ticks(self):
        self.b.step(0.2, 1.0, 0.3, False)                    # start turning
        v1, _, _ = self.b.step(0.8, 1, 1, False)
        v2, _, _ = self.b.step(0.8, 1, 1, False)
        v3, _, _ = self.b.step(0.8, 1, 1, False)
        self.assertEqual((v1, v2), (0.0, 0.0))               # still turning after 1-2 clear ticks
        self.assertEqual(v3, 0.15)                           # resumes after 3
        self.b.step(0.2, 1.0, 0.3, False)
        self.b.step(0.8, 1, 1, False)
        self.b.step(0.2, 1, 1, False)                        # blocked again -> counter resets
        self.assertEqual(self.b._clear_count, 0)

    def test_nan_front_is_not_treated_as_blocked_here(self):
        # fault handling (stop) is the controller's job; the behaviour just must not crash
        v, w, _ = self.b.step(math.nan, math.inf, math.inf, False)
        self.assertEqual(v, 0.15)

    def test_side_wall_nudge(self):
        v, w, _ = self.b.step(math.inf, 0.1, 1.0, False)
        self.assertLess(w, 0)                                # wall on the left -> steer right


# ----------------------------------------------------------------------------- controller (lane mode)
class TestControllerLane(unittest.TestCase):
    def test_centered_lane_clear_drives_straight(self):
        c, m = make_ctrl(lane_frame(W // 2))
        i = c.step()
        self.assertEqual(i.reason, "lane following")
        self.assertGreater(i.v, 0)
        self.assertLess(abs(i.w), 0.15)

    def test_lane_right_turns_right_and_left_turns_left(self):
        c, _ = make_ctrl(lane_frame(500, 420))
        self.assertLess(c.step().w, -0.2)
        c, _ = make_ctrl(lane_frame(140, 220))
        self.assertGreater(c.step().w, 0.2)

    def test_close_ultrasonic_stops_even_if_camera_sees_nothing(self):
        c, _ = make_ctrl(lane_frame(W // 2), front=0.2)
        i = c.step()
        self.assertEqual(i.v, 0.0)
        self.assertTrue(i.obstacle)

    def test_red_obstacle_in_path_stops(self):
        c, _ = make_ctrl(lane_frame(W // 2, obstacle=((260, 300), (380, 470))))
        i = c.step()
        self.assertEqual(i.v, 0.0)
        self.assertTrue(i.obstacle)

    def test_red_obstacle_far_to_the_side_is_ignored(self):
        c, _ = make_ctrl(lane_frame(W // 2, obstacle=((10, 300), (90, 470))))
        self.assertGreater(c.step().v, 0)

    def test_lane_lost_stops(self):
        c, _ = make_ctrl(np.full((H, W, 3), GREY, np.uint8))
        i = c.step()
        self.assertEqual(i.v, 0.0)
        self.assertIn("lane lost", i.reason)

    def test_stale_camera_stops(self):
        c, _ = make_ctrl(lane_frame(W // 2), cam_age=2.0)
        self.assertEqual(c.step().v, 0.0)

    def test_no_camera_frame_yet_stops(self):
        cfg = RobotConfig()
        c = RobotController(cfg, FakeCamera(None), MockMotors(cfg.drive), MockUltrasonic(), mode="lane")
        self.assertEqual(c.step().v, 0.0)

    def test_sonar_fault_stops_when_required(self):
        c, _ = make_ctrl(lane_frame(W // 2), front=math.nan)
        i = c.step()
        self.assertEqual(i.v, 0.0)

    def test_sonar_fault_tolerated_when_not_required(self):
        cfg = RobotConfig()
        cfg.control.require_range_sensor = False
        c, _ = make_ctrl(lane_frame(W // 2), front=math.nan, cfg=cfg)
        self.assertGreater(c.step().v, 0)

    def test_commands_reach_the_motors(self):
        c, m = make_ctrl(lane_frame(W // 2))
        c.step()
        self.assertGreater(m.last_duties[0], 0)
        self.assertGreater(m.last_duties[1], 0)

    def test_invalid_combinations_rejected(self):
        cfg = RobotConfig()
        with self.assertRaises(ValueError):
            RobotController(cfg, None, MockMotors(cfg.drive), MockUltrasonic(), mode="lane", perception="none")


class TestControllerRoam(unittest.TestCase):
    def test_roam_ultrasonic_only_no_camera(self):
        cfg = RobotConfig()
        c = RobotController(cfg, None, MockMotors(cfg.drive), MockUltrasonic({"front": math.inf}),
                            mode="roam", perception="none")
        self.assertGreater(c.step().v, 0)

    def test_roam_blocked_turns_toward_open_side(self):
        cfg = RobotConfig()
        sonar = MockUltrasonic({"front": 0.2, "left": 1.5, "right": 0.3})
        c = RobotController(cfg, None, MockMotors(cfg.drive), sonar, mode="roam", perception="none")
        i = c.step()
        self.assertEqual(i.v, 0.0)
        self.assertGreater(i.w, 0)

    def test_roam_sonar_fault_stops(self):
        cfg = RobotConfig()
        c = RobotController(cfg, None, MockMotors(cfg.drive), MockUltrasonic({"front": math.nan}),
                            mode="roam", perception="none")
        i = c.step()
        self.assertEqual((i.v, i.w), (0.0, 0.0))
        self.assertIn("fault", i.reason)

    def test_roam_with_camera_turns_away_from_visual_obstacle(self):
        frame = np.full((H, W, 3), GREY, np.uint8)
        cv2.rectangle(frame, (400, 300), (520, 470), RED, -1)   # right of centre but still in the corridor
        cfg = RobotConfig()
        cfg.obstacle.corridor_frac = 0.8
        c, _ = make_ctrl(frame, mode="roam", perception="cv", cfg=cfg)
        i = c.step()
        self.assertEqual(i.v, 0.0)
        self.assertGreater(i.w, 0)


# ----------------------------------------------------------------------------- telemetry
class FakeMqtt:
    def __init__(self):
        self.sent = []

    def publish(self, topic, payload):
        self.sent.append((topic, payload))


class TestTelemetry(unittest.TestCase):
    def test_publishes_json_and_is_rate_limited(self):
        from robot.config import TelemetryConfig
        client = FakeMqtt()
        t = MqttTelemetry(TelemetryConfig(period_s=10.0, topic="agv/status"), client=client)
        t.publish({"a": 1})
        t.publish({"a": 2})
        self.assertEqual(len(client.sent), 1)
        self.assertEqual(json.loads(client.sent[0][1]), {"a": 1})


# ----------------------------------------------------------------------------- closed loop with the 2D simulator
class SimRig:
    """Fake camera + motors + sonar driven by agv_vision.sim2d. Motor duties are converted back to
    wheel speeds (inverse of wheel_duties) so the whole chain command -> duty -> motion is exercised."""

    def __init__(self, world, robot_pose, cfg, dt=0.1):
        from agv_vision.sim2d import CameraModel
        self.world, self.pose, self.cfg, self.dt, self.t = world, robot_pose, cfg, dt, 0.0
        self.cam_model = CameraModel()
        self.cmd = (0.0, 0.0)
        self.motors = self._Motors(self)
        self.camera = self._Cam(self)
        self.sonar = self._Sonar(self)

    class _Motors:
        def __init__(self, rig):
            self.rig = rig
            self.last_duties = (0.0, 0.0)

        def drive(self, v, w):
            self.last_duties = wheel_duties(v, w, self.rig.cfg.drive)

        def stop(self):
            self.last_duties = (0.0, 0.0)

        def close(self):
            pass

    class _Cam:
        def __init__(self, rig):
            self.rig = rig

        def read(self):
            from agv_vision.sim2d import render_camera
            r = self.rig
            return render_camera(r.world, r.pose, r.cam_model), r.t

    class _Sonar:
        def __init__(self, rig):
            self.rig = rig

        def read(self):
            from agv_vision.sim2d import simulated_range
            d = simulated_range(self.rig.world, self.rig.pose)
            return {"front": d if d <= 2.0 else math.inf, "left": math.inf, "right": math.inf}

    def advance(self):
        d, c = self.cfg.drive, self.cfg.drive
        def duty_to_speed(duty):
            if duty == 0:
                return 0.0
            frac = (abs(duty) - c.min_duty) / (c.max_duty - c.min_duty)
            return math.copysign(frac * c.max_speed_mps, duty)
        dl, dr = self.motors.last_duties
        vl, vr = duty_to_speed(dl), duty_to_speed(dr)
        v, w = (vl + vr) / 2.0, (vr - vl) / c.wheel_base_m
        self.pose.step(v, w, self.dt)
        self.t += self.dt


class TestClosedLoopWithSim(unittest.TestCase):
    def run_sim(self, world, pose, seconds):
        from agv_vision.sim2d import cross_track_error
        cfg = RobotConfig()
        rig = SimRig(world, pose, cfg)
        ctrl = RobotController(cfg, rig.camera, rig.motors, rig.sonar, mode="lane", perception="cv",
                               clock=lambda: rig.t)
        ctes, reason = [], ""
        for _ in range(int(seconds / rig.dt)):
            info = ctrl.step()
            reason = info.reason
            rig.advance()
            ctes.append(cross_track_error(world, rig.pose))
            if any(math.hypot(o.x - rig.pose.x, o.y - rig.pose.y) < o.size * 0.5 + 0.05 for o in world.obstacles):
                return rig, ctes, "collision"
        return rig, ctes, reason

    def test_follows_curved_lane_through_the_real_controller(self):
        from agv_vision.sim2d import Robot, World
        w = World(lane_amp=0.25)
        rig, ctes, reason = self.run_sim(w, Robot(0.0, 0.2, 0.0), 40)
        self.assertGreater(rig.pose.x, 4.0)
        self.assertLess(float(np.mean(ctes[len(ctes) // 4:])), 0.06)    # after the initial transient

    def test_stops_before_obstacle_on_lane(self):
        from agv_vision.sim2d import Obstacle, Robot, World
        w = World(lane_amp=0.0, obstacles=[Obstacle(3.0, 0.0)])
        rig, ctes, reason = self.run_sim(w, Robot(0.0, 0.0, 0.0), 40)
        self.assertNotEqual(reason, "collision")
        self.assertIn("obstacle", reason)
        self.assertGreater(3.0 - rig.pose.x, 0.3)                       # stopped with a gap in front of it


# ----------------------------------------------------------------------------- real gpiozero code on mock pins
try:
    from gpiozero import Device
    from gpiozero.pins.mock import MockFactory, MockPWMPin, MockTriggerPin
    HAVE_GPIOZERO = True
except Exception:                                                      # pragma: no cover
    HAVE_GPIOZERO = False


@unittest.skipUnless(HAVE_GPIOZERO, "gpiozero not installed")
class TestGpiozeroMockPins(unittest.TestCase):
    def tearDown(self):
        try:
            Device.pin_factory.reset()
        except Exception:
            pass
        Device.pin_factory = None

    def test_l298n_pin_levels_forward_backward_stop(self):
        from robot.motors import L298NMotors
        Device.pin_factory = MockFactory(pin_class=MockPWMPin)
        cfg = DriveConfig()
        m = L298NMotors(cfg)
        m.drive(0.15, 0)
        self.assertAlmostEqual(m._left.forward_device.value, 0.675, places=2)
        self.assertEqual(m._left.backward_device.value, 0)
        self.assertAlmostEqual(m._right.forward_device.value, 0.675, places=2)
        m.drive(-0.15, 0)
        self.assertEqual(m._left.forward_device.value, 0)
        self.assertAlmostEqual(m._left.backward_device.value, 0.675, places=2)
        m.stop()
        self.assertEqual((m._left.value, m._right.value), (0, 0))
        m.close()

    def test_ultrasonic_distance_out_of_range_and_fault(self):
        from robot.ultrasonic import UltrasonicArray
        Device.pin_factory = MockFactory()
        f = Device.pin_factory
        f.pin(6)
        f.pin(5, pin_class=MockTriggerPin, echo_pin=f.pin(6), echo_time=0.004)     # ~0.69 m
        f.pin(20)
        f.pin(16, pin_class=MockTriggerPin, echo_pin=f.pin(20), echo_time=0.030)   # beyond 2 m
        f.pin(26)
        f.pin(21)                                                                   # never echoes -> fault
        cfg = UltrasonicConfig(max_distance_m=2.0, sensors={"front": SonarPins(5, 6), "left": SonarPins(16, 20),
                                                             "right": SonarPins(21, 26)})
        old_hook = threading.excepthook
        threading.excepthook = lambda *a: None                         # gpiozero worker threads race the teardown
        warnings.simplefilter("ignore")
        try:
            u = UltrasonicArray(cfg)
            time.sleep(0.6)
            t0 = time.time()
            r = u.read()
            self.assertLess(time.time() - t0, 0.1)                     # must not block
            self.assertAlmostEqual(r["front"], 0.69, delta=0.08)
            self.assertTrue(math.isinf(r["left"]))
            self.assertTrue(math.isnan(r["right"]))
            u.close()
        finally:
            threading.excepthook = old_hook


if __name__ == "__main__":
    unittest.main()
