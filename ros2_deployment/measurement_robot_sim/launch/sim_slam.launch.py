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

    world = os.path.join(pkg_share, "worlds", "pipe_environment.world")
    xacro_file = os.path.join(pkg_share, "urdf", "measurement_robot.urdf.xacro")
    slam_params = os.path.join(pkg_share, "config", "slam_params.yaml")
    rviz_config = os.path.join(pkg_share, "rviz", "measurement_robot.rviz")

    gui = LaunchConfiguration("gui")
    start_slam = LaunchConfiguration("start_slam")
    start_rviz = LaunchConfiguration("start_rviz")
    spawn_x = LaunchConfiguration("spawn_x")
    spawn_y = LaunchConfiguration("spawn_y")
    spawn_z = LaunchConfiguration("spawn_z")
    robot_description = ParameterValue(Command(["xacro ", xacro_file]), value_type=str)

    gazebo_model_path = os.path.dirname(pkg_share)
    existing_model_path = os.environ.get("GAZEBO_MODEL_PATH", "")
    if existing_model_path:
        gazebo_model_path += os.pathsep + existing_model_path

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("start_slam", default_value="true"),
        DeclareLaunchArgument("start_rviz", default_value="true"),
        DeclareLaunchArgument("spawn_x", default_value="-14.5"),
        DeclareLaunchArgument("spawn_y", default_value="0.10"),
        DeclareLaunchArgument("spawn_z", default_value="0.08"),
        SetEnvironmentVariable("GAZEBO_MODEL_PATH", gazebo_model_path),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_share, "launch", "gazebo.launch.py")),
            launch_arguments={"world": world, "gui": gui, "verbose": "false"}.items(),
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
                ),
                Node(
                    package="measurement_robot_sim",
                    executable="slip_event_logger.py",
                    name="slip_event_logger",
                    output="screen",
                    parameters=[{"use_sim_time": True}],
                ),
                Node(
                    package="measurement_robot_sim",
                    executable="magnetic_adhesion.py",
                    name="magnetic_adhesion",
                    output="screen",
                    parameters=[{"use_sim_time": True}],
                ),
                IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(slam_share, "launch", "online_async_launch.py")
                ),
                launch_arguments={
                    "use_sim_time": "true",
                    "slam_params_file": slam_params,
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
                arguments=["-d", rviz_config],
                parameters=[{"use_sim_time": True}],
                condition=IfCondition(start_rviz),
            )],
        ),
    ])
