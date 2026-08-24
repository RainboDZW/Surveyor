#!/usr/bin/env python3
"""Static-map localization with deterministic pipe-route execution."""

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
    localization_launch = os.path.join(
        nav2_share, "launch", "localization_launch.py"
    )
    rviz_config = os.path.join(nav2_share, "rviz", "nav2_default_view.rviz")
    world = os.path.join(pkg_share, "worlds", "pipe_environment_mapping.world")
    ekf_params = os.path.join(pkg_share, "config", "ekf_navigation.yaml")
    amcl_params = os.path.join(
        pkg_share, "config", "amcl_pipe_constrained.yaml"
    )
    route_params = os.path.join(pkg_share, "config", "pipe_route.yaml")

    # Maps are installed with this package.  Resolving them through pkg_share
    # is independent of whether colcon was invoked from the repository root or
    # from ros2_deployment/.
    default_map = os.path.join(
        pkg_share,
        "maps",
        "pipe_complete_02m_manual_v1.yaml",
    )

    gui = LaunchConfiguration("gui")
    start_rviz = LaunchConfiguration("start_rviz")
    map_yaml = LaunchConfiguration("map")
    spawn_x = LaunchConfiguration("spawn_x")
    spawn_y = LaunchConfiguration("spawn_y")
    spawn_z = LaunchConfiguration("spawn_z")
    initial_pose_x = LaunchConfiguration("initial_pose_x")
    initial_pose_y = LaunchConfiguration("initial_pose_y")
    initial_pose_yaw = LaunchConfiguration("initial_pose_yaw")
    anchor_x = LaunchConfiguration("anchor_x")
    anchor_y = LaunchConfiguration("anchor_y")
    anchor_yaw = LaunchConfiguration("anchor_yaw")
    straight_speed = LaunchConfiguration("straight_speed")
    high_section_speed = LaunchConfiguration("high_section_speed")
    turn_speed = LaunchConfiguration("turn_speed")

    configured_amcl_params = RewrittenYaml(
        source_file=amcl_params,
        param_rewrites={
            "amcl.ros__parameters.initial_pose.x": initial_pose_x,
            "amcl.ros__parameters.initial_pose.y": initial_pose_y,
            "amcl.ros__parameters.initial_pose.yaw": initial_pose_yaw,
        },
        convert_types=True,
    )

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(simulation_launch),
        launch_arguments={
            "gui": gui,
            "start_slam": "false",
            "start_rviz": "false",
            "start_slip_nodes": "false",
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
                    # Navigation uses the event only.  AMCL owns map -> odom;
                    # never inject a map coordinate into the local EKF.
                    "enable_anchor": False,
                }],
            )
        ],
    )

    crest_relocalizer = TimerAction(
        period=4.5,
        actions=[
            Node(
                package="measurement_robot_sim",
                executable="crest_amcl_relocalizer.py",
                name="crest_amcl_relocalizer",
                output="screen",
                parameters=[{
                    "use_sim_time": True,
                    "crest_x": ParameterValue(anchor_x, value_type=float),
                    "crest_y": ParameterValue(anchor_y, value_type=float),
                    "crest_yaw": ParameterValue(anchor_yaw, value_type=float),
                }],
            )
        ],
    )

    localization = TimerAction(
        period=5.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(localization_launch),
                launch_arguments={
                    "map": map_yaml,
                    "use_sim_time": "true",
                    "params_file": configured_amcl_params,
                    "autostart": "true",
                    "use_composition": "False",
                }.items(),
            )
        ],
    )

    constrained_navigator = TimerAction(
        period=7.0,
        actions=[
            Node(
                package="measurement_robot_sim",
                executable="pipe_constrained_navigator.py",
                name="pipe_constrained_navigator",
                output="screen",
                parameters=[
                    route_params,
                    {
                        "use_sim_time": True,
                        "straight_speed": ParameterValue(
                            straight_speed, value_type=float
                        ),
                        "high_section_speed": ParameterValue(
                            high_section_speed, value_type=float
                        ),
                        "turn_speed": ParameterValue(turn_speed, value_type=float),
                    },
                ],
            )
        ],
    )

    rviz = TimerAction(
        period=8.0,
        actions=[
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="screen",
                arguments=["-d", rviz_config],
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
        DeclareLaunchArgument("initial_pose_x", default_value="0.0"),
        DeclareLaunchArgument("initial_pose_y", default_value="0.0"),
        DeclareLaunchArgument("initial_pose_yaw", default_value="0.0"),
        DeclareLaunchArgument("anchor_x", default_value="17.23"),
        DeclareLaunchArgument("anchor_y", default_value="0.0"),
        DeclareLaunchArgument("anchor_yaw", default_value="0.0"),
        DeclareLaunchArgument("straight_speed", default_value="0.25"),
        DeclareLaunchArgument("high_section_speed", default_value="0.15"),
        DeclareLaunchArgument("turn_speed", default_value="0.15"),
        simulation,
        ekf,
        slope_anchor,
        crest_relocalizer,
        localization,
        constrained_navigator,
        rviz,
    ])
