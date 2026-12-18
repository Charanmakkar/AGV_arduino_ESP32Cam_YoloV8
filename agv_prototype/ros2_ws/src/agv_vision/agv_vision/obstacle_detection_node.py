"""ROS2 node: camera image -> obstacle-in-path flag + detections.

Subscribes : <image_topic>                 sensor_msgs/Image
Publishes  : /agv/obstacle/detected        std_msgs/Bool     True if an obstacle is in the driving corridor
             /agv/obstacle/detections      std_msgs/String   JSON list of {label, conf, box:[x1,y1,x2,y2], in_path}
             /agv/obstacle/debug_image     sensor_msgs/Image (annotated, optional)

detector_mode: "yolo"  - YOLOv8n only
               "color" - red-blob detector only (good for the plain Gazebo obstacles)
               "both"  - union of the two
"""
import json
import time

import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String

from agv_vision.obstacle_detector import (
    ColorObstacleDetector, YoloObstacleDetector, draw_detections, in_path,
)


class ObstacleDetectionNode(Node):
    def __init__(self):
        super().__init__("obstacle_detection_node")

        self.declare_parameter("image_topic", "/agv/camera/image_raw")
        self.declare_parameter("detector_mode", "color")       # yolo | color | both
        self.declare_parameter("yolo_weights", "yolov8n.pt")
        self.declare_parameter("yolo_conf", 0.4)
        self.declare_parameter("yolo_imgsz", 320)
        self.declare_parameter("yolo_device", "auto")          # auto | cpu | mps | cuda:0
        self.declare_parameter("yolo_classes", [-1])           # [-1] = all classes
        self.declare_parameter("color_min_area", 400)
        self.declare_parameter("corridor_frac", 0.5)
        self.declare_parameter("min_bottom_frac", 0.6)
        self.declare_parameter("min_area_frac", 0.0)
        self.declare_parameter("publish_debug_image", True)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        mode = g("detector_mode")
        self.detectors = []
        if mode in ("color", "both"):
            self.detectors.append(ColorObstacleDetector(min_area=g("color_min_area")))
        if mode in ("yolo", "both"):
            classes = [c for c in g("yolo_classes") if c >= 0] or None
            self.detectors.append(YoloObstacleDetector(
                g("yolo_weights"), g("yolo_conf"), g("yolo_imgsz"), g("yolo_device"), classes))
        if not self.detectors:
            raise ValueError(f"Unknown detector_mode '{mode}' (use yolo | color | both)")

        self.corridor_frac = g("corridor_frac")
        self.min_bottom_frac = g("min_bottom_frac")
        self.min_area_frac = g("min_area_frac")
        self.publish_debug = g("publish_debug_image")
        self.bridge = CvBridge()
        self._fps_t, self._fps_n = time.monotonic(), 0

        self.pub_flag = self.create_publisher(Bool, "/agv/obstacle/detected", 10)
        self.pub_dets = self.create_publisher(String, "/agv/obstacle/detections", 10)
        self.pub_debug = self.create_publisher(Image, "/agv/obstacle/debug_image", 1)
        self.create_subscription(Image, g("image_topic"), self.on_image, qos_profile_sensor_data)
        self.get_logger().info(f"Obstacle detection ({mode}) listening on {g('image_topic')}")

    def on_image(self, msg: Image):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        h, w = frame.shape[:2]

        dets = []
        for det in self.detectors:
            dets.extend(det.detect(frame))
        flags = [in_path(d, w, h, self.corridor_frac, self.min_bottom_frac, self.min_area_frac)
                 for d in dets]

        self.pub_flag.publish(Bool(data=any(flags)))
        self.pub_dets.publish(String(data=json.dumps([
            {"label": d.label, "conf": round(d.conf, 3),
             "box": [d.x1, d.y1, d.x2, d.y2], "in_path": f}
            for d, f in zip(dets, flags)])))

        if self.publish_debug and self.pub_debug.get_subscription_count() > 0:
            dbg = self.bridge.cv2_to_imgmsg(draw_detections(frame, dets, flags), encoding="bgr8")
            dbg.header = msg.header
            self.pub_debug.publish(dbg)

        # log inference rate every ~5 s (useful for the Pi latency benchmark later)
        self._fps_n += 1
        now = time.monotonic()
        if now - self._fps_t >= 5.0:
            self.get_logger().info(f"obstacle pipeline: {self._fps_n / (now - self._fps_t):.1f} FPS")
            self._fps_t, self._fps_n = now, 0


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleDetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
