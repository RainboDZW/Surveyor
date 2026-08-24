#!/usr/bin/env python3
"""Isolated Gazebo test for the two staggered red 2 mm obstacles."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_share = get_package_share_directory("measurement_robot_sim")
    simulation_launch = os.path.join(pkg_share, "launch", "sim_slam.launch.py")
    test_world = os.path.join(
        pkg_share, "worlds", "pipe_environment_red_bump_test.world"
    )

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("start_rviz", default_value="false"),
        DeclareLaunchArgument("spawn_x", default_value="3.05"),
        DeclareLaunchArgument("spawn_y", default_value="0.10"),
        DeclareLaunchArgument("spawn_z", default_value="1.21"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(simulation_launch),
            launch_arguments={
                "gui": LaunchConfiguration("gui"),
                "start_slam": "false",
                "start_rviz": LaunchConfiguration("start_rviz"),
                "start_slip_nodes": "false",
                "start_magnetic_adhesion": "false",
                "start_slope_scan_filter": "false",
                "world_file": test_world,
                "spawn_x": LaunchConfiguration("spawn_x"),
                "spawn_y": LaunchConfiguration("spawn_y"),
                "spawn_z": LaunchConfiguration("spawn_z"),
                # Keep the verified wheel dynamics and disable Gazebo's
                # optional wheel-slip/fdir effects.  The red collisions are
                # therefore the only experimental dynamics in this test.
                "wheel_mu1": "3.0",
                "wheel_mu2": "2.0",
                "wheel_slip2": "0.0",
                "wheel_use_fdir1": "false",
                "wheel_use_slip2": "false",
                "odometry_source": "0",
                "odom_topic": "/wheel/odom_raw",
                "publish_odom_tf": "true",
            }.items(),
        ),
    ])
