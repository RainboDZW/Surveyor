#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("measurement_robot_sim")
    simulation_launch = os.path.join(pkg_share, "launch", "sim_slam.launch.py")
    mapping_world = os.path.join(
        pkg_share, "worlds", "pipe_environment_mapping.world"
    )
    mapping_params = os.path.join(
        pkg_share, "config", "slam_mapping_params.yaml"
    )
    mapping_rviz = os.path.join(
        pkg_share, "rviz", "measurement_robot_mapping.rviz"
    )

    gui = LaunchConfiguration("gui")
    start_slam = LaunchConfiguration("start_slam")
    start_rviz = LaunchConfiguration("start_rviz")
    start_controller = LaunchConfiguration("start_controller")
    spawn_x = LaunchConfiguration("spawn_x")
    spawn_y = LaunchConfiguration("spawn_y")
    spawn_z = LaunchConfiguration("spawn_z")

    return LaunchDescription(
        [
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("start_slam", default_value="true"),
            DeclareLaunchArgument("start_rviz", default_value="true"),
            DeclareLaunchArgument("start_controller", default_value="false"),
            DeclareLaunchArgument("spawn_x", default_value="-14.5"),
            DeclareLaunchArgument("spawn_y", default_value="0.10"),
            DeclareLaunchArgument("spawn_z", default_value="0.08"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(simulation_launch),
                launch_arguments={
                    "gui": gui,
                    "start_slam": start_slam,
                    "start_rviz": start_rviz,
                    # Mapping must remain independent of the experimental
                    # encoder-slip detector and adaptive compensation chain.
                    "start_slip_nodes": "false",
                    "start_magnetic_adhesion": "false",
                    "start_slope_scan_filter": "true",
                    # High rolling grip + controlled lateral compliance for
                    # four-wheel skid steering in the narrow pipe.
                    "wheel_mu1": "3.0",
                    "wheel_mu2": "0.35",
                    "wheel_slip2": "0.02",
                    # Simulation mapping must follow the physical Gazebo pose;
                    # encoder odometry diverges whenever wheels spin at a wall.
                    "odometry_source": "1",
                    "world_file": mapping_world,
                    "slam_params_file": mapping_params,
                    "rviz_config_file": mapping_rviz,
                    "spawn_x": spawn_x,
                    "spawn_y": spawn_y,
                    "spawn_z": spawn_z,
                }.items(),
            ),
            TimerAction(
                period=5.0,
                actions=[
                    Node(
                        package="measurement_robot_cpp_controller",
                        executable="controller_node",
                        name="measurement_robot_cpp_controller",
                        output="screen",
                        parameters=[
                            {
                                "use_sim_time": True,
                                "enable_slip_compensation": False,
                                "simulate_motor_model": True,
                            }
                        ],
                        condition=IfCondition(start_controller),
                    )
                ],
            ),
        ]
    )
