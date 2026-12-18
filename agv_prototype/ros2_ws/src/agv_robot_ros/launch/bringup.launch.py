"""Bring up the whole robot: motors + ultrasonic + camera + CV pipeline + fusion.

  ros2 launch agv_robot_ros bringup.launch.py                       # USB camera on /dev/video0
  ros2 launch agv_robot_ros bringup.launch.py mock:=true            # no motors/GPIO: prints commands only
  ros2 launch agv_robot_ros bringup.launch.py camera:=none          # you start your own camera node
  ros2 launch agv_robot_ros bringup.launch.py video_device:=/dev/video2 detector_mode:=both
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    proto = os.environ.get("AGV_PROTOTYPE_DIR", os.path.expanduser("~/agv_prototype"))
    default_params = os.path.join(get_package_share_directory("agv_robot_ros"), "config", "robot_params.yaml")
    default_robot_cfg = os.path.join(proto, "config", "robot.yaml")

    params = LaunchConfiguration("params_file")
    robot_cfg = LaunchConfiguration("robot_config")
    mock = LaunchConfiguration("mock")
    env = {"AGV_PROTOTYPE_DIR": proto}

    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=default_params),
        DeclareLaunchArgument("robot_config", default_value=default_robot_cfg),
        DeclareLaunchArgument("mock", default_value="false"),
        DeclareLaunchArgument("camera", default_value="v4l2", description="v4l2 | none"),
        DeclareLaunchArgument("video_device", default_value="/dev/video0"),
        DeclareLaunchArgument("detector_mode", default_value="color", description="color | yolo | both"),

        Node(package="agv_robot_ros", executable="motor_driver_node", name="motor_driver_node", output="screen",
             parameters=[params, {"robot_config": robot_cfg, "mock": mock}], additional_env=env),
        Node(package="agv_robot_ros", executable="ultrasonic_node", name="ultrasonic_node", output="screen",
             parameters=[params, {"robot_config": robot_cfg, "mock": mock}], additional_env=env),

        Node(package="v4l2_camera", executable="v4l2_camera_node", name="camera", output="screen",
             condition=IfCondition(PythonExpression(["'", LaunchConfiguration("camera"), "' == 'v4l2'"])),
             parameters=[{"video_device": LaunchConfiguration("video_device"), "image_size": [640, 480]}],
             remappings=[("image_raw", "/agv/camera/image_raw")]),

        Node(package="agv_vision", executable="lane_detection_node", name="lane_detection_node",
             parameters=[params], output="screen"),
        Node(package="agv_vision", executable="obstacle_detection_node", name="obstacle_detection_node",
             parameters=[params, {"detector_mode": LaunchConfiguration("detector_mode")}], output="screen"),
        Node(package="agv_vision", executable="fusion_node", name="fusion_node",
             parameters=[params], output="screen"),
    ])
