#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
source /home/dzw/measurement_robot_ws/install/setup.bash
export ROS_DOMAIN_ID=25
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
echo "Keyboard teleop publishes /cmd_vel_request. Start the slip-aware Simulink bridge before driving."
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_request
