import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(
        get_package_share_directory("measurement_robot_cpp_controller"),
        "config",
        "controller_params.yaml",
    )
    return LaunchDescription(
        [
            Node(
                package="measurement_robot_cpp_controller",
                executable="controller_node",
                name="measurement_robot_cpp_controller",
                output="screen",
                parameters=[params],
            )
        ]
    )
