"""Exercises the ROS2 node code with a tiny fake `rclpy` (no ROS install needed).
This checks our logic and imports; it is NOT a substitute for running the nodes under real ROS2."""
import math
import os
import sys
import types
import unittest

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
SRC = os.path.join(ROOT, "ros2_ws", "src")
sys.path.insert(0, ROOT)
import robot  # noqa: E402,F401
sys.path.insert(0, os.path.join(SRC, "agv_robot_ros"))


# ----------------------------------------------------------------- minimal fake ROS2 API
class _Time:
    def __init__(self, ns):
        self.nanoseconds = ns

    def __sub__(self, o):
        return _Time(self.nanoseconds - o.nanoseconds)

    def to_msg(self):
        return self.nanoseconds


class _Clock:
    def __init__(self, owner):
        self.owner = owner

    def now(self):
        return _Time(int(self.owner.sim_time_s * 1e9))


class _Logger:
    def info(self, *_):
        pass

    warn = error = info


class _Param:
    def __init__(self, v):
        self.value = v


class FakeNode:
    sim_time_s = 0.0
    instances = []

    def __init__(self, name):
        self._params, self.subs, self.pubs, self.timers = {}, {}, {}, []
        FakeNode.instances.append(self)

    def declare_parameter(self, name, default=None):
        self._params.setdefault(name, default)

    def get_parameter(self, name):
        return _Param(self._params[name])

    def create_publisher(self, typ, topic, qos):
        pub = types.SimpleNamespace(topic=topic, sent=[])
        pub.publish = pub.sent.append
        pub.get_subscription_count = lambda: 0
        self.pubs[topic] = pub
        return pub

    def create_subscription(self, typ, topic, cb, qos):
        self.subs[topic] = cb

    def create_timer(self, period, cb):
        self.timers.append(cb)

    def get_clock(self):
        return _Clock(self)

    def get_logger(self):
        return _Logger()

    def destroy_node(self):
        pass


def _mk(name, **attrs):
    m = types.ModuleType(name)
    m.__dict__.update(attrs)
    return m


class _Msg:
    def __init__(self, **kw):
        self.__dict__.update(kw)


class Bool(_Msg):
    pass


class Float32(_Msg):
    pass


class String(_Msg):
    pass


class Twist:
    def __init__(self):
        self.linear = types.SimpleNamespace(x=0.0)
        self.angular = types.SimpleNamespace(z=0.0)


class Range:
    ULTRASOUND = 0

    def __init__(self):
        self.header = types.SimpleNamespace(stamp=None, frame_id="")
        self.range = self.min_range = self.max_range = self.field_of_view = 0.0
        self.radiation_type = None


class LaserScan(_Msg):
    pass


def install_fakes():
    sys.modules.update({
        "rclpy": _mk("rclpy", init=lambda **k: None, shutdown=lambda: None, spin=lambda n: None, ok=lambda: True),
        "rclpy.node": _mk("rclpy.node", Node=FakeNode),
        "rclpy.qos": _mk("rclpy.qos", qos_profile_sensor_data=object()),
        "std_msgs": _mk("std_msgs"),
        "std_msgs.msg": _mk("std_msgs.msg", Bool=Bool, Float32=Float32, String=String),
        "geometry_msgs": _mk("geometry_msgs"),
        "geometry_msgs.msg": _mk("geometry_msgs.msg", Twist=Twist),
        "sensor_msgs": _mk("sensor_msgs"),
        "sensor_msgs.msg": _mk("sensor_msgs.msg", Range=Range, LaserScan=LaserScan),
    })


install_fakes()
sys.path.insert(0, os.path.join(SRC, "agv_vision"))
from agv_vision import fusion_node  # noqa: E402
from agv_robot_ros import motor_driver_node, ultrasonic_node  # noqa: E402


def make_fusion(**params):
    FakeNode.sim_time_s = 100.0
    n = fusion_node.FusionNode.__new__(fusion_node.FusionNode)
    # run __init__ with parameter overrides injected before declaration
    orig = FakeNode.declare_parameter

    def declare(self, name, default=None):
        self._params.setdefault(name, params.get(name, default))
    FakeNode.declare_parameter = declare
    try:
        fusion_node.FusionNode.__init__(n)
    finally:
        FakeNode.declare_parameter = orig
    return n


def feed_ok_lane_and_vision(n, steering=0.2):
    n.subs["/agv/lane/found"](Bool(data=True))
    n.subs["/agv/lane/steering"](Float32(data=steering))
    n.subs["/agv/obstacle/detected"](Bool(data=False))


def rng(distance, max_range=2.0):
    r = Range()
    r.range, r.min_range, r.max_range = distance, 0.02, max_range
    return r


class TestFusionRangeTopics(unittest.TestCase):
    def setUp(self):
        FakeNode.sim_time_s = 100.0

    def last_cmd(self, n):
        return n.pubs["/cmd_vel"].sent[-1]

    def test_drives_when_range_clear(self):
        n = make_fusion(scan_topic="", range_topics=["/agv/range/front"], require_range_sensor=True)
        feed_ok_lane_and_vision(n)
        n.subs["/agv/range/front"](rng(2.0))          # == max_range -> clear
        n.control_loop()
        self.assertGreater(self.last_cmd(n).linear.x, 0)

    def test_close_range_stops_and_flags_event(self):
        n = make_fusion(scan_topic="", range_topics=["/agv/range/front"])
        feed_ok_lane_and_vision(n)
        n.subs["/agv/range/front"](rng(0.2))
        n.control_loop()
        self.assertEqual(self.last_cmd(n).linear.x, 0.0)
        self.assertTrue(n.pubs["/agv/obstacle_event"].sent[-1].data)

    def test_no_range_messages_stops_when_required(self):
        n = make_fusion(scan_topic="", range_topics=["/agv/range/front"], require_range_sensor=True)
        feed_ok_lane_and_vision(n)
        n.control_loop()
        self.assertEqual(self.last_cmd(n).linear.x, 0.0)

    def test_range_going_stale_stops(self):
        n = make_fusion(scan_topic="", range_topics=["/agv/range/front"], require_range_sensor=True)
        feed_ok_lane_and_vision(n)
        n.subs["/agv/range/front"](rng(2.0))
        n.control_loop()
        self.assertGreater(self.last_cmd(n).linear.x, 0)
        FakeNode.sim_time_s += 1.0                      # sensor silent for 1 s; lane/vision refreshed
        feed_ok_lane_and_vision(n)
        n.control_loop()
        self.assertEqual(self.last_cmd(n).linear.x, 0.0)

    def test_nearest_of_multiple_sensors_wins(self):
        n = make_fusion(scan_topic="", range_topics=["/agv/range/front", "/agv/range/left"])
        feed_ok_lane_and_vision(n)
        n.subs["/agv/range/front"](rng(2.0))
        n.subs["/agv/range/left"](rng(0.15))
        n.control_loop()
        self.assertEqual(self.last_cmd(n).linear.x, 0.0)

    def test_nan_range_ignored_so_it_goes_stale(self):
        n = make_fusion(scan_topic="", range_topics=["/agv/range/front"], require_range_sensor=True)
        feed_ok_lane_and_vision(n)
        n.subs["/agv/range/front"](rng(math.nan))
        n.control_loop()
        self.assertEqual(self.last_cmd(n).linear.x, 0.0)

    def test_laserscan_path_still_works(self):
        n = make_fusion(scan_topic="/scan", range_topics=[""])
        feed_ok_lane_and_vision(n)
        n.subs["/scan"](LaserScan(ranges=[0.2], angle_min=0.0, angle_increment=0.1, range_min=0.05, range_max=10.0))
        n.control_loop()
        self.assertEqual(self.last_cmd(n).linear.x, 0.0)


class TestHardwareNodes(unittest.TestCase):
    def test_motor_driver_clamps_and_drives_mock(self):
        n = motor_driver_node.MotorDriverNode.__new__(motor_driver_node.MotorDriverNode)
        orig = FakeNode.declare_parameter

        def declare(self, name, default=None):
            self._params.setdefault(name, True if name == "mock" else default)
        FakeNode.declare_parameter = declare
        try:
            motor_driver_node.MotorDriverNode.__init__(n)
        finally:
            FakeNode.declare_parameter = orig
        t = Twist()
        t.linear.x, t.angular.z = 5.0, 9.0                 # absurd command
        n.subs["/cmd_vel"](t)
        l, r = n.motors.last_duties
        self.assertLessEqual(max(abs(l), abs(r)), 1.0 + 1e-9)
        self.assertGreater(r, l)                           # +w -> left turn
        n.shutdown()
        self.assertEqual(n.motors.last_duties, (0.0, 0.0))

    def test_ultrasonic_node_publishes_range_messages(self):
        n = ultrasonic_node.UltrasonicNode.__new__(ultrasonic_node.UltrasonicNode)
        orig = FakeNode.declare_parameter

        def declare(self, name, default=None):
            self._params.setdefault(name, True if name == "mock" else default)
        FakeNode.declare_parameter = declare
        try:
            ultrasonic_node.UltrasonicNode.__init__(n)
        finally:
            FakeNode.declare_parameter = orig
        n.tick()
        self.assertEqual(set(n.pubs), {"front", "left", "right"})            # keyed by sensor name
        self.assertEqual(n.pubs["front"].topic, "/agv/range/front")
        msg = n.pubs["front"].sent[-1]
        self.assertEqual(msg.range, msg.max_range)         # mock "nothing in range" -> max_range
        self.assertEqual(msg.header.frame_id, "range_front")

    def test_ultrasonic_node_skips_faulted_sensor(self):
        from robot.ultrasonic import MockUltrasonic
        n = ultrasonic_node.UltrasonicNode.__new__(ultrasonic_node.UltrasonicNode)
        orig = FakeNode.declare_parameter

        def declare(self, name, default=None):
            self._params.setdefault(name, True if name == "mock" else default)
        FakeNode.declare_parameter = declare
        try:
            ultrasonic_node.UltrasonicNode.__init__(n)
        finally:
            FakeNode.declare_parameter = orig
        n.sonar = MockUltrasonic({"front": math.nan, "left": 0.5, "right": math.inf})
        n.tick()
        self.assertEqual(n.pubs["front"].sent, [])          # fault -> nothing published
        self.assertAlmostEqual(n.pubs["left"].sent[-1].range, 0.5)


if __name__ == "__main__":
    unittest.main()
