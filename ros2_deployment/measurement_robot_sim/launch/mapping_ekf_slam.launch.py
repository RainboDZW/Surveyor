#!/usr/bin/env python3
"""Clean mapping world with wheel+IMU EKF and slam_toolbox."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory("measurement_robot_sim")
    slam_share = get_package_share_directory("slam_toolbox")
    simulation_launch = os.path.join(pkg_share, "launch", "sim_slam.launch.py")
    world = os.path.join(pkg_share, "worlds", "pipe_environment_mapping.world")
    slam_params = os.path.join(pkg_share, "config", "slam_mapping_params.yaml")
    ekf_params = os.path.join(pkg_share, "config", "ekf_mapping.yaml")
    rviz_config = os.path.join(
        pkg_share, "rviz", "measurement_robot_ekf_mapping.rviz"
    )

    gui = LaunchConfiguration("gui")
    start_mapping_rviz = LaunchConfiguration("start_mapping_rviz")
    spawn_x = LaunchConfiguration("spawn_x")
    spawn_y = LaunchConfiguration("spawn_y")
    spawn_z = LaunchConfiguration("spawn_z")
    anchor_x = LaunchConfiguration("anchor_x")
    anchor_y = LaunchConfiguration("anchor_y")
    anchor_yaw = LaunchConfiguration("anchor_yaw")
    enable_anchor = LaunchConfiguration("enable_anchor")

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(simulation_launch),
        launch_arguments={
            "gui": gui,
            "start_slam": "false",
            "start_rviz": "false",
            "start_slip_nodes": "false",
            # Keep the proven narrow-pipe mapping physics.  The experimental
            # adhesion node is disabled so localization changes do not alter
            # the vehicle dynamics baseline.
            "start_magnetic_adhesion": "false",
            "start_slope_scan_filter": "true",
            "world_file": world,
            "spawn_x": spawn_x,
            "spawn_y": spawn_y,
            "spawn_z": spawn_z,
            "wheel_mu1": "3.0",
            "wheel_mu2": "0.35",
            "wheel_slip2": "0.02",
            # Raw encoder odometry is an EKF input and must not publish TF.
            "odometry_source": "0",
            "odom_topic": "/wheel/odom_raw",
            "publish_odom_tf": "false",
        }.items(),
    )

    ekf = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[ekf_params, {"use_sim_time": True}],
        remappings=[("odometry/filtered", "/odometry/filtered")],
    )

    slope_anchor = TimerAction(
        period=4.0,
        actions=[
            Node(
                package="measurement_robot_sim",
                executable="slope_state_anchor.py",
                name="slope_state_anchor",
                output="screen",
                parameters=[{
                    "use_sim_time": True,
                    "anchor_x": ParameterValue(anchor_x, value_type=float),
                    "anchor_y": ParameterValue(anchor_y, value_type=float),
                    "anchor_yaw": ParameterValue(anchor_yaw, value_type=float),
                    "enable_anchor": ParameterValue(enable_anchor, value_type=bool),
                }],
            )
        ],
    )

    slam = TimerAction(
        period=5.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(slam_share, "launch", "online_async_launch.py")
                ),
                launch_arguments={
                    "use_sim_time": "true",
                    "slam_params_file": slam_params,
                }.items(),
            )
        ],
    )

    rviz = TimerAction(
        period=6.0,
        actions=[
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="screen",
                arguments=["-d", rviz_config],
                parameters=[{"use_sim_time": True}],
                condition=IfCondition(start_mapping_rviz),
            )
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("start_mapping_rviz", default_value="true"),
        DeclareLaunchArgument("spawn_x", default_value="-14.5"),
        DeclareLaunchArgument("spawn_y", default_value="0.10"),
        DeclareLaunchArgument("spawn_z", default_value="0.08"),
        # Local odom origin is at spawn; crest world x is approximately 2.73 m.
        DeclareLaunchArgument("anchor_x", default_value="17.23"),
        DeclareLaunchArgument("anchor_y", default_value="0.0"),
        DeclareLaunchArgument("anchor_yaw", default_value="0.0"),
        DeclareLaunchArgument("enable_anchor", default_value="true"),
        simulation,
        ekf,
        slope_anchor,
        slam,
        rviz,
    ])
