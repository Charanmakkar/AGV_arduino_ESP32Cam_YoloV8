"""ROS2 node: HC-SR04 sensors -> sensor_msgs/Range on /agv/range/<name> (front, left, right).

Nothing in range -> range == max_range (consumers treat that as "clear").
Sensor fault / no data -> nothing is published, so consumers see the topic go stale and can stop.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range

from agv_robot_ros._robot_import import import_robot


class UltrasonicNode(Node):
    def __init__(self):
        super().__init__("ultrasonic_node")
        import_robot()
        from robot.config import default_config_path, load_config
        from robot.ultrasonic import MockUltrasonic, UltrasonicArray

        self.declare_parameter("robot_config", default_config_path())
        self.declare_parameter("mock", False)
        self.declare_parameter("rate_hz", 10.0)
        self.declare_parameter("topic_prefix", "/agv/range")
        self.declare_parameter("fov_rad", 0.26)

        cfg = load_config(self.get_parameter("robot_config").value)
        self.max_range = float(cfg.ultrasonic.max_distance_m)
        self.fov = float(self.get_parameter("fov_rad").value)
        self.sonar = MockUltrasonic() if self.get_parameter("mock").value else UltrasonicArray(cfg.ultrasonic)
        prefix = self.get_parameter("topic_prefix").value
        self.pubs = {n: self.create_publisher(Range, f"{prefix}/{n}", qos_profile_sensor_data)
                     for n in (cfg.ultrasonic.sensors if not self.get_parameter("mock").value else ("front", "left", "right"))}
        self.create_timer(1.0 / float(self.get_parameter("rate_hz").value), self.tick)
        self.get_logger().info(f"publishing ultrasonic ranges on {prefix}/{{{','.join(self.pubs)}}}")

    def tick(self):
        stamp = self.get_clock().now().to_msg()
        for name, d in self.sonar.read().items():
            if name not in self.pubs or math.isnan(d):
                continue                                         # fault -> let the topic go stale
            m = Range()
            m.header.stamp = stamp
            m.header.frame_id = f"range_{name}"
            m.radiation_type = Range.ULTRASOUND
            m.field_of_view = self.fov
            m.min_range, m.max_range = 0.02, self.max_range
            m.range = self.max_range if math.isinf(d) else float(d)
            self.pubs[name].publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = UltrasonicNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.sonar.close()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
