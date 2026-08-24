#!/usr/bin/env python3
"""Static-map Nav2 test for the lower straight pipe section."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    pkg_share = get_package_share_directory("measurement_robot_sim")
    nav2_share = get_package_share_directory("nav2_bringup")
    simulation_launch = os.path.join(pkg_share, "launch", "sim_slam.launch.py")
    nav2_launch = os.path.join(nav2_share, "launch", "bringup_launch.py")
    nav2_rviz = os.path.join(nav2_share, "rviz", "nav2_default_view.rviz")
    world = os.path.join(pkg_share, "worlds", "pipe_environment_mapping.world")
    ekf_params = os.path.join(pkg_share, "config", "ekf_mapping.yaml")
    nav2_params = os.path.join(pkg_share, "config", "nav2_pipe_straight.yaml")
    nav_to_pose_bt = os.path.join(
        pkg_share, "behavior_trees", "navigate_to_pose_pipe_safe.xml"
    )
    nav_through_poses_bt = os.path.join(
        pkg_share, "behavior_trees", "navigate_through_poses_pipe_safe.xml"
    )
    configured_nav2_params = RewrittenYaml(
        source_file=nav2_params,
        param_rewrites={
            "default_nav_to_pose_bt_xml": nav_to_pose_bt,
            "default_nav_through_poses_bt_xml": nav_through_poses_bt,
        },
        convert_types=True,
    )

    # In this isolated colcon workspace the package share lives at
    # <workspace>/install/<package>/share/<package>.
    workspace = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(pkg_share))))
    default_map = os.path.join(workspace, "maps", "pipe_complete_02m_denoised.yaml")

    gui = LaunchConfiguration("gui")
    start_rviz = LaunchConfiguration("start_rviz")
    map_yaml = LaunchConfiguration("map")
    spawn_x = LaunchConfiguration("spawn_x")
    spawn_y = LaunchConfiguration("spawn_y")
    spawn_z = LaunchConfiguration("spawn_z")
    straight_only = LaunchConfiguration("straight_only")
    max_linear_speed = LaunchConfiguration("max_linear_speed")
    max_angular_speed = LaunchConfiguration("max_angular_speed")

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(simulation_launch),
        launch_arguments={
            "gui": gui,
            "start_slam": "false",
            "start_rviz": "false",
            "start_slip_nodes": "false",
            "start_magnetic_adhesion": "false",
            "start_slope_scan_filter": "false",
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

    nav2 = TimerAction(
        period=5.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(nav2_launch),
                launch_arguments={
                    "map": map_yaml,
                    "use_sim_time": "true",
                    "params_file": configured_nav2_params,
                    "autostart": "true",
                    # Humble's bringup uses this value in a PythonExpression;
                    # preserve Python boolean spelling rather than lower-case YAML.
                    "use_composition": "False",
                }.items(),
            ),
            Node(
                package="measurement_robot_sim",
                executable="nav2_cmd_vel_relay.py",
                name="nav2_cmd_vel_relay",
                output="screen",
                parameters=[{
                    "use_sim_time": True,
                    "input_topic": "/cmd_vel",
                    "output_topic": "/cmd_vel_request",
                    "straight_only": ParameterValue(
                        straight_only, value_type=bool
                    ),
                    "forward_only": True,
                    "max_linear_speed": ParameterValue(
                        max_linear_speed, value_type=float
                    ),
                    "max_angular_speed": ParameterValue(
                        max_angular_speed, value_type=float
                    ),
                }],
            ),
        ],
    )

    rviz = TimerAction(
        period=7.0,
        actions=[
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="screen",
                arguments=["-d", nav2_rviz],
                parameters=[{"use_sim_time": True}],
                condition=IfCondition(start_rviz),
            )
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("start_rviz", default_value="true"),
        DeclareLaunchArgument("map", default_value=default_map),
        DeclareLaunchArgument("spawn_x", default_value="-14.5"),
        DeclareLaunchArgument("spawn_y", default_value="0.10"),
        DeclareLaunchArgument("spawn_z", default_value="0.08"),
        DeclareLaunchArgument(
            "straight_only",
            default_value="true",
            description="Force angular.z to zero for lower-straight diagnosis",
        ),
        DeclareLaunchArgument(
            "max_linear_speed",
            default_value="0.05",
            description="Maximum forwarded linear speed in m/s",
        ),
        DeclareLaunchArgument(
            "max_angular_speed",
            default_value="0.10",
            description="Maximum angular speed when straight_only is false",
        ),
        simulation,
        ekf,
        nav2,
        rviz,
    ])
