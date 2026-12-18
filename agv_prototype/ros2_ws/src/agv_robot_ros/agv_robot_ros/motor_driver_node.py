"""ROS2 node: /cmd_vel (geometry_msgs/Twist) -> L298N motors.

linear.x (m/s) and angular.z (rad/s, +ve = left) are converted to wheel duties by robot.motors.
Safety: commands are clamped, and the robot.motors watchdog stops the wheels if /cmd_vel goes quiet
(config drive.cmd_timeout_s), so a crashed upstream node cannot leave the robot driving.
"""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

from agv_robot_ros._robot_import import import_robot


class MotorDriverNode(Node):
    def __init__(self):
        super().__init__("motor_driver_node")
        import_robot()
        from robot.config import default_config_path, load_config
        from robot.motors import L298NMotors, MockMotors

        self.declare_parameter("robot_config", default_config_path())
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("mock", False)
        self.declare_parameter("max_linear", 0.25)      # m/s hard clamp
        self.declare_parameter("max_angular", 1.5)      # rad/s hard clamp

        cfg = load_config(self.get_parameter("robot_config").value)
        self.max_lin = float(self.get_parameter("max_linear").value)
        self.max_ang = float(self.get_parameter("max_angular").value)
        self.motors = MockMotors(cfg.drive, verbose=True) if self.get_parameter("mock").value else L298NMotors(cfg.drive)
        self.create_subscription(Twist, self.get_parameter("cmd_vel_topic").value, self.on_cmd, 10)
        self.get_logger().info("motor driver ready (watchdog %.2fs)" % cfg.drive.cmd_timeout_s)

    def on_cmd(self, msg: Twist):
        v = max(-self.max_lin, min(self.max_lin, msg.linear.x))
        w = max(-self.max_ang, min(self.max_ang, msg.angular.z))
        self.motors.drive(v, w)

    def shutdown(self):
        try:
            self.motors.stop()
            self.motors.close()
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = MotorDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
