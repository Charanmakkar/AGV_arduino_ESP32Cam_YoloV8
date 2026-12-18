"""ROS2 node: fuse lane steering + camera obstacle flag + range scan -> /cmd_vel.

Subscribes : /agv/lane/found, /agv/lane/steering        (lane_detection_node)
             /agv/obstacle/detected                     (obstacle_detection_node)
             <scan_topic>  sensor_msgs/LaserScan        (simulated LiDAR; set scan_topic: "" to disable)
             <range_topics> sensor_msgs/Range           (ultrasonic sensors, e.g. /agv/range/front)
Publishes  : <cmd_vel_topic>  geometry_msgs/Twist
             /agv/obstacle_event  std_msgs/Bool         (for the CPS / MQTT telemetry layer)
             /agv/fusion/status   std_msgs/String       (human-readable state)
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import Bool, Float32, String

from agv_vision.fusion_logic import FusionConfig, FusionInputs, decide


class FusionNode(Node):
    def __init__(self):
        super().__init__("fusion_node")

        c = FusionConfig()
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("scan_topic", "/scan")           # "" = do not use a LaserScan
        self.declare_parameter("range_topics", [""])            # e.g. ["/agv/range/front"]; [""] = none
        self.declare_parameter("front_sector_deg", 30.0)   # +/- around straight ahead
        self.declare_parameter("control_rate_hz", 20.0)
        self.declare_parameter("linear_speed", c.linear_speed)
        self.declare_parameter("stop_distance_m", c.stop_distance_m)
        self.declare_parameter("lane_timeout_s", c.lane_timeout_s)
        self.declare_parameter("vision_timeout_s", c.vision_timeout_s)
        self.declare_parameter("range_timeout_s", c.range_timeout_s)
        self.declare_parameter("require_range_sensor", c.require_range_sensor)
        self.declare_parameter("avoid_behavior", c.avoid_behavior)
        self.declare_parameter("avoid_turn_speed", c.avoid_turn_speed)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.cfg = FusionConfig(
            linear_speed=g("linear_speed"), stop_distance_m=g("stop_distance_m"),
            lane_timeout_s=g("lane_timeout_s"), vision_timeout_s=g("vision_timeout_s"),
            range_timeout_s=g("range_timeout_s"), require_range_sensor=g("require_range_sensor"),
            avoid_behavior=g("avoid_behavior"), avoid_turn_speed=g("avoid_turn_speed"),
        )
        self.front_sector = math.radians(g("front_sector_deg"))

        # latest inputs + the (node-clock) time each one arrived
        self.lane_found, self.steering = False, 0.0
        self.vision_obstacle = False
        self._t_lane = self._t_vision = None
        # latest (distance_m, arrival_time) per range source; fused as the minimum over fresh sources
        self._ranges = {}

        self.pub_cmd = self.create_publisher(Twist, g("cmd_vel_topic"), 10)
        self.pub_event = self.create_publisher(Bool, "/agv/obstacle_event", 10)
        self.pub_status = self.create_publisher(String, "/agv/fusion/status", 10)

        self.create_subscription(Bool, "/agv/lane/found", self.on_lane_found, 10)
        self.create_subscription(Float32, "/agv/lane/steering", self.on_steering, 10)
        self.create_subscription(Bool, "/agv/obstacle/detected", self.on_vision, 10)
        if g("scan_topic"):
            self.create_subscription(LaserScan, g("scan_topic"), self.on_scan, qos_profile_sensor_data)
        for topic in [t for t in g("range_topics") if t]:
            self.create_subscription(
                Range, topic, lambda msg, key=topic: self.on_range(key, msg), qos_profile_sensor_data)
            self.get_logger().info(f"using range sensor topic {topic}")

        self.create_timer(1.0 / g("control_rate_hz"), self.control_loop)
        self._last_reason = ""
        self.get_logger().info("Fusion node ready (safety-first: vision OR range triggers stop)")

    # ---- callbacks -------------------------------------------------------
    def _now(self):
        return self.get_clock().now()

    def on_lane_found(self, msg: Bool):
        self.lane_found = msg.data
        self._t_lane = self._now()

    def on_steering(self, msg: Float32):
        self.steering = msg.data
        self._t_lane = self._now()

    def on_vision(self, msg: Bool):
        self.vision_obstacle = msg.data
        self._t_vision = self._now()

    def on_scan(self, msg: LaserScan):
        lo, hi = -self.front_sector, self.front_sector
        best = math.inf
        for i, r in enumerate(msg.ranges):
            ang = msg.angle_min + i * msg.angle_increment
            # wrap to [-pi, pi]
            ang = math.atan2(math.sin(ang), math.cos(ang))
            if lo <= ang <= hi and msg.range_min < r < msg.range_max and math.isfinite(r):
                best = min(best, r)
        self._ranges["__scan__"] = (best, self._now())

    def on_range(self, key: str, msg: Range):
        # an HC-SR04 that hears nothing reports max_range -> "no obstacle"; NaN/garbage is ignored (goes stale)
        if math.isnan(msg.range):
            return
        d = math.inf if msg.range >= msg.max_range else max(msg.range, msg.min_range)
        self._ranges[key] = (d, self._now())

    # ---- control loop ----------------------------------------------------
    def _age(self, t):
        return math.inf if t is None else (self._now() - t).nanoseconds * 1e-9

    def _fused_range(self):
        """(nearest fresh distance, age of the freshest source); stale sources are ignored."""
        ages = {k: self._age(t) for k, (_, t) in self._ranges.items()}
        fresh = [self._ranges[k][0] for k, a in ages.items() if a <= self.cfg.range_timeout_s]
        return (min(fresh) if fresh else math.inf), (min(ages.values()) if ages else math.inf)

    def control_loop(self):
        range_min, range_age = self._fused_range()
        out = decide(FusionInputs(
            lane_found=self.lane_found, lane_age_s=self._age(self._t_lane), steering=self.steering,
            vision_obstacle=self.vision_obstacle, vision_age_s=self._age(self._t_vision),
            range_min_m=range_min, range_age_s=range_age,
        ), self.cfg)

        cmd = Twist()
        cmd.linear.x = float(out.linear)
        cmd.angular.z = float(out.angular)
        self.pub_cmd.publish(cmd)
        self.pub_event.publish(Bool(data=out.obstacle_event))
        self.pub_status.publish(String(data=out.reason))

        if out.reason != self._last_reason:  # log only on state change
            self.get_logger().info(out.reason)
            self._last_reason = out.reason


def main(args=None):
    rclpy.init(args=args)
    node = FusionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # best effort: tell the robot to stop when the node exits
        try:
            node.pub_cmd.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
