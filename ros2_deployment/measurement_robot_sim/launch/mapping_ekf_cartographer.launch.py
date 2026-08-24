#!/usr/bin/env python3
"""Clean mapping world with wheel+IMU EKF and Cartographer 2D."""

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
    simulation_launch = os.path.join(pkg_share, "launch", "sim_slam.launch.py")
    world = os.path.join(pkg_share, "worlds", "pipe_environment_mapping.world")
    ekf_params = os.path.join(pkg_share, "config", "ekf_mapping.yaml")
    cartographer_config = os.path.join(pkg_share, "config")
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
    start_terrain_map = LaunchConfiguration("start_terrain_map")
    segment_ramp_trajectory = LaunchConfiguration("segment_ramp_trajectory")
    start_persistent_map = LaunchConfiguration("start_persistent_map")

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(simulation_launch),
        launch_arguments={
            "gui": gui,
            "start_slam": "false",
            "start_rviz": "false",
            "start_slip_nodes": "false",
            # Reproduce the teammate contact profile without the broken
            # adhesion path; keep the corrected two-pair drive geometry.
            "start_magnetic_adhesion": "false",
            "start_slope_scan_filter": "true",
            "world_file": world,
            "spawn_x": spawn_x,
            "spawn_y": spawn_y,
            "spawn_z": spawn_z,
            "wheel_mu1": "3.0",
            "wheel_mu2": "2.0",
            "wheel_slip2": "0.0",
            "wheel_use_fdir1": "false",
            "wheel_use_slip2": "false",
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

    terrain_map = Node(
        package="measurement_robot_sim",
        executable="terrain_elevation_map",
        name="terrain_elevation_map",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "map_frame": "map",
            "origin_world_x": ParameterValue(spawn_x, value_type=float),
            "origin_world_y": ParameterValue(spawn_y, value_type=float),
            "resolution": 0.01,
            "map_publish_period": 2.0,
            # First ascent: wheel progress 0.965 corresponded to about 0.857
            # geometric progress, hence 0.857 / 0.965 ~= 0.89.
            "ramp_encoder_scale": 0.89,
            "odom_topic": "/wheel/odom_raw",
            "imu_topic": "/imu/data_raw",
            "state_topic": "/slope/state",
        }],
        condition=IfCondition(start_terrain_map),
    )

    cartographer = TimerAction(
        period=5.0,
        actions=[
            Node(
                package="cartographer_ros",
                executable="cartographer_node",
                name="cartographer_node",
                output="screen",
                parameters=[{"use_sim_time": True}],
                arguments=[
                    "-configuration_directory", cartographer_config,
                    "-configuration_basename", "pipe_cartographer_2d.lua",
                ],
                remappings=[
                    ("scan", "/mapping/scan"),
                    ("imu", "/imu/data_raw"),
                    ("odom", "/odometry/filtered"),
                ],
            ),
            Node(
                package="cartographer_ros",
                executable="cartographer_occupancy_grid_node",
                name="cartographer_occupancy_grid_node",
                output="screen",
                parameters=[{"use_sim_time": True}],
                arguments=[
                    "-resolution", "0.02",
                    "-publish_period_sec", "0.5",
                ],
            ),
        ],
    )

    trajectory_manager = TimerAction(
        period=5.5,
        actions=[
            Node(
                package="measurement_robot_sim",
                executable="cartographer_slope_trajectory_manager.py",
                name="cartographer_slope_trajectory_manager",
                output="screen",
                parameters=[{
                    "use_sim_time": True,
                    "configuration_directory": cartographer_config,
                    "configuration_basename": "pipe_cartographer_2d.lua",
                    "anchor_x": ParameterValue(anchor_x, value_type=float),
                    "anchor_y": ParameterValue(anchor_y, value_type=float),
                    "anchor_yaw": ParameterValue(anchor_yaw, value_type=float),
                    "initial_trajectory_id": 0,
                }],
                condition=IfCondition(segment_ramp_trajectory),
            )
        ],
    )

    persistent_map = Node(
        package="measurement_robot_sim",
        executable="persistent_occupancy_map.py",
        name="persistent_occupancy_map",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "input_topic": "/map",
            "output_topic": "/map_persistent",
            "occupied_threshold": 65,
            "force_ramp_corridor": True,
            "ramp_end_x": ParameterValue(anchor_x, value_type=float),
            "ramp_horizontal_length": 1.13,
            "ramp_center_y": ParameterValue(anchor_y, value_type=float),
            "ramp_half_width": 0.08,
            "ramp_connection_padding": 0.12,
        }],
        condition=IfCondition(start_persistent_map),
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
        DeclareLaunchArgument("anchor_x", default_value="17.23"),
        DeclareLaunchArgument("anchor_y", default_value="0.0"),
        DeclareLaunchArgument("anchor_yaw", default_value="0.0"),
        DeclareLaunchArgument("enable_anchor", default_value="true"),
        DeclareLaunchArgument("start_terrain_map", default_value="true"),
        DeclareLaunchArgument("segment_ramp_trajectory", default_value="true"),
        DeclareLaunchArgument("start_persistent_map", default_value="true"),
        simulation,
        ekf,
        slope_anchor,
        terrain_map,
        cartographer,
        trajectory_manager,
        persistent_map,
        rviz,
    ])
