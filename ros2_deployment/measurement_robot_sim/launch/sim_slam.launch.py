#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory("measurement_robot_sim")
    gazebo_share = get_package_share_directory("gazebo_ros")
    slam_share = get_package_share_directory("slam_toolbox")

    default_world = os.path.join(pkg_share, "worlds", "pipe_environment.world")
    xacro_file = os.path.join(pkg_share, "urdf", "measurement_robot.urdf.xacro")
    default_slam_params = os.path.join(pkg_share, "config", "slam_params.yaml")
    default_rviz_config = os.path.join(pkg_share, "rviz", "measurement_robot.rviz")

    gui = LaunchConfiguration("gui")
    start_slam = LaunchConfiguration("start_slam")
    start_rviz = LaunchConfiguration("start_rviz")
    start_slip_nodes = LaunchConfiguration("start_slip_nodes")
    start_magnetic_adhesion = LaunchConfiguration("start_magnetic_adhesion")
    start_slope_scan_filter = LaunchConfiguration("start_slope_scan_filter")
    world_file = LaunchConfiguration("world_file")
    slam_params_file = LaunchConfiguration("slam_params_file")
    rviz_config_file = LaunchConfiguration("rviz_config_file")
    spawn_x = LaunchConfiguration("spawn_x")
    spawn_y = LaunchConfiguration("spawn_y")
    spawn_z = LaunchConfiguration("spawn_z")
    wheel_mu1 = LaunchConfiguration("wheel_mu1")
    wheel_mu2 = LaunchConfiguration("wheel_mu2")
    wheel_slip2 = LaunchConfiguration("wheel_slip2")
    wheel_use_fdir1 = LaunchConfiguration("wheel_use_fdir1")
    wheel_use_slip2 = LaunchConfiguration("wheel_use_slip2")
    odometry_source = LaunchConfiguration("odometry_source")
    odom_topic = LaunchConfiguration("odom_topic")
    publish_odom_tf = LaunchConfiguration("publish_odom_tf")
    robot_description = ParameterValue(
        Command([
            "xacro ", xacro_file,
            " wheel_mu1:=", wheel_mu1,
            " wheel_mu2:=", wheel_mu2,
            " wheel_slip2:=", wheel_slip2,
            " wheel_use_fdir1:=", wheel_use_fdir1,
            " wheel_use_slip2:=", wheel_use_slip2,
            " odometry_source:=", odometry_source,
            " odom_topic:=", odom_topic,
            " publish_odom_tf:=", publish_odom_tf,
        ]),
        value_type=str,
    )

    gazebo_model_path = os.path.dirname(pkg_share)
    existing_model_path = os.environ.get("GAZEBO_MODEL_PATH", "")
    if existing_model_path:
        gazebo_model_path += os.pathsep + existing_model_path

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("start_slam", default_value="true"),
        DeclareLaunchArgument("start_rviz", default_value="true"),
        DeclareLaunchArgument("start_slip_nodes", default_value="true"),
        DeclareLaunchArgument("start_magnetic_adhesion", default_value="true"),
        DeclareLaunchArgument("start_slope_scan_filter", default_value="false"),
        DeclareLaunchArgument("world_file", default_value=default_world),
        DeclareLaunchArgument("slam_params_file", default_value=default_slam_params),
        DeclareLaunchArgument("rviz_config_file", default_value=default_rviz_config),
        DeclareLaunchArgument("spawn_x", default_value="-14.5"),
        DeclareLaunchArgument("spawn_y", default_value="0.10"),
        DeclareLaunchArgument("spawn_z", default_value="0.08"),
        DeclareLaunchArgument("wheel_mu1", default_value="3.0"),
        DeclareLaunchArgument("wheel_mu2", default_value="2.0"),
        DeclareLaunchArgument("wheel_slip2", default_value="0.0"),
        DeclareLaunchArgument("wheel_use_fdir1", default_value="true"),
        DeclareLaunchArgument("wheel_use_slip2", default_value="true"),
        DeclareLaunchArgument("odometry_source", default_value="0"),
        DeclareLaunchArgument("odom_topic", default_value="/odom"),
        DeclareLaunchArgument("publish_odom_tf", default_value="true"),
        SetEnvironmentVariable("GAZEBO_MODEL_PATH", gazebo_model_path),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_share, "launch", "gazebo.launch.py")),
            launch_arguments={"world": world_file, "gui": gui, "verbose": "false"}.items(),
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_description, "use_sim_time": True}],
        ),
        TimerAction(
            period=3.0,
            actions=[Node(
                package="gazebo_ros",
                executable="spawn_entity.py",
                arguments=[
                    "-topic", "robot_description",
                    "-entity", "measurement_robot",
                    "-x", spawn_x, "-y", spawn_y, "-z", spawn_z, "-Y", "0.0",
                ],
                output="screen",
            )],
        ),
        TimerAction(
            period=5.0,
            actions=[
                Node(
                    package="measurement_robot_sim",
                    executable="slam_imu_velocity_fusion.py",
                    name="slam_imu_velocity_fusion",
                    output="screen",
                    parameters=[{"use_sim_time": True}],
                    condition=IfCondition(start_slip_nodes),
                ),
                Node(
                    package="measurement_robot_sim",
                    executable="slip_sensor_bridge.py",
                    name="slip_sensor_bridge",
                    output="screen",
                    parameters=[{
                        "use_sim_time": True,
                        "world_x_offset": ParameterValue(spawn_x, value_type=float),
                    }],
                    condition=IfCondition(start_slip_nodes),
                ),
                Node(
                    package="measurement_robot_sim",
                    executable="slip_event_logger.py",
                    name="slip_event_logger",
                    output="screen",
                    parameters=[{"use_sim_time": True}],
                    condition=IfCondition(start_slip_nodes),
                ),
                Node(
                    package="measurement_robot_sim",
                    executable="magnetic_adhesion.py",
                    name="magnetic_adhesion",
                    output="screen",
                    parameters=[{"use_sim_time": True}],
                    condition=IfCondition(start_magnetic_adhesion),
                ),
                Node(
                    package="measurement_robot_sim",
                    executable="slope_scan_filter.py",
                    name="slope_scan_filter",
                    output="screen",
                    parameters=[{"use_sim_time": True}],
                    condition=IfCondition(start_slope_scan_filter),
                ),
                IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(slam_share, "launch", "online_async_launch.py")
                ),
                launch_arguments={
                    "use_sim_time": "true",
                    "slam_params_file": slam_params_file,
                }.items(),
                condition=IfCondition(start_slam),
                ),
            ],
        ),
        TimerAction(
            period=6.0,
            actions=[Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="screen",
                arguments=["-d", rviz_config_file],
                parameters=[{"use_sim_time": True}],
                condition=IfCondition(start_rviz),
            )],
        ),
    ])
