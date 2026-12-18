"""Launch the full CV pipeline: lane detection + obstacle detection + fusion."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(get_package_share_directory("agv_vision"), "config", "params.yaml")
    params = LaunchConfiguration("params_file")

    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=default_params),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        Node(package="agv_vision", executable="lane_detection_node", name="lane_detection_node",
             parameters=[params, {"use_sim_time": LaunchConfiguration("use_sim_time")}], output="screen"),
        Node(package="agv_vision", executable="obstacle_detection_node", name="obstacle_detection_node",
             parameters=[params, {"use_sim_time": LaunchConfiguration("use_sim_time")}], output="screen"),
        Node(package="agv_vision", executable="fusion_node", name="fusion_node",
             parameters=[params, {"use_sim_time": LaunchConfiguration("use_sim_time")}], output="screen"),
    ])
