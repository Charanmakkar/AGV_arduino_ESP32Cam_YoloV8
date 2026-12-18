"""ROS2 node: camera image -> lane offset + steering command.

Subscribes : <image_topic>            sensor_msgs/Image
Publishes  : /agv/lane/found          std_msgs/Bool
             /agv/lane/offset         std_msgs/Float32   normalised offset [-1, 1]
             /agv/lane/steering       std_msgs/Float32   angular.z command (rad/s), +ve = left
             /agv/lane/debug_image    sensor_msgs/Image  (annotated, optional)
"""
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32

from agv_vision.lane_detector import LaneDetector, LaneParams, PID, draw_debug


class LaneDetectionNode(Node):
    def __init__(self):
        super().__init__("lane_detection_node")

        d = LaneParams()
        self.declare_parameter("image_topic", "/agv/camera/image_raw")
        self.declare_parameter("publish_debug_image", True)
        self.declare_parameter("roi_top_frac", d.roi_top_frac)
        self.declare_parameter("hsv_lower", list(d.hsv_lower))
        self.declare_parameter("hsv_upper", list(d.hsv_upper))
        self.declare_parameter("canny_low", d.canny_low)
        self.declare_parameter("canny_high", d.canny_high)
        self.declare_parameter("hough_threshold", d.hough_threshold)
        self.declare_parameter("hough_min_line_length", d.hough_min_line_length)
        self.declare_parameter("hough_max_line_gap", d.hough_max_line_gap)
        self.declare_parameter("min_angle_deg", d.min_angle_deg)
        self.declare_parameter("min_mask_pixels", d.min_mask_pixels)
        self.declare_parameter("kp", 1.2)
        self.declare_parameter("ki", 0.0)
        self.declare_parameter("kd", 0.15)
        self.declare_parameter("max_angular", 1.0)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        params = LaneParams(
            roi_top_frac=g("roi_top_frac"),
            hsv_lower=tuple(int(v) for v in g("hsv_lower")),
            hsv_upper=tuple(int(v) for v in g("hsv_upper")),
            canny_low=g("canny_low"), canny_high=g("canny_high"),
            hough_threshold=g("hough_threshold"),
            hough_min_line_length=g("hough_min_line_length"),
            hough_max_line_gap=g("hough_max_line_gap"),
            min_angle_deg=g("min_angle_deg"),
            min_mask_pixels=g("min_mask_pixels"),
        )
        self.detector = LaneDetector(params)
        self.pid = PID(g("kp"), g("ki"), g("kd"), out_limit=g("max_angular"))
        self.bridge = CvBridge()
        self.publish_debug = g("publish_debug_image")

        self.pub_found = self.create_publisher(Bool, "/agv/lane/found", 10)
        self.pub_offset = self.create_publisher(Float32, "/agv/lane/offset", 10)
        self.pub_steer = self.create_publisher(Float32, "/agv/lane/steering", 10)
        self.pub_debug = self.create_publisher(Image, "/agv/lane/debug_image", 1)
        self.create_subscription(Image, g("image_topic"), self.on_image, qos_profile_sensor_data)
        self.get_logger().info(f"Lane detection listening on {g('image_topic')}")

    def on_image(self, msg: Image):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        res = self.detector.detect(frame)

        self.pub_found.publish(Bool(data=bool(res.found)))
        if res.found:
            self.pub_offset.publish(Float32(data=float(res.offset_norm)))
            # lane on the right (offset > 0) -> turn right -> negative angular.z
            steer = -self.pid.update(res.offset_norm, now=self._stamp_s(msg))
            self.pub_steer.publish(Float32(data=float(steer)))
        else:
            self.pid.reset()

        if self.publish_debug and self.pub_debug.get_subscription_count() > 0:
            dbg = self.bridge.cv2_to_imgmsg(draw_debug(frame, res), encoding="bgr8")
            dbg.header = msg.header
            self.pub_debug.publish(dbg)

    @staticmethod
    def _stamp_s(msg: Image):
        """Message time in seconds (works with sim time); None if unstamped."""
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        return t if t > 0.0 else None


def main(args=None):
    rclpy.init(args=args)
    node = LaneDetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
