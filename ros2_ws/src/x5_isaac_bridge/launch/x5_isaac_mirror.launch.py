import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory("x5_isaac_bridge")
    default_params = os.path.join(package_share, "config", "x5_isaac_bridge.yaml")
    params_file = LaunchConfiguration("params_file")

    return LaunchDescription(
        [
            DeclareLaunchArgument("params_file", default_value=default_params),
            Node(
                package="x5_isaac_bridge",
                executable="x5_isaac_mirror",
                name="x5_isaac_mirror",
                output="screen",
                parameters=[params_file],
            ),
        ]
    )
