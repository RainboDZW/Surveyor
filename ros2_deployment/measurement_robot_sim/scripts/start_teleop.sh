#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
SCRIPT_PATH="$(readlink -f "${BASH_SOURCE[0]}")"
PACKAGE_DIR="$(cd "$(dirname "${SCRIPT_PATH}")/.." && pwd)"
WORKSPACE_DIR="$(cd "${PACKAGE_DIR}/.." && pwd)"
source "${WORKSPACE_DIR}/install/setup.bash"
export ROS_DOMAIN_ID=25
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
echo "Keyboard teleop publishes /cmd_vel_request. Start the matching Simulink bridge before driving."
echo "Narrow-pipe defaults: speed=0.08 m/s, turn=0.30 rad/s. Use q/z and w/x for fine adjustment."
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -r cmd_vel:=/cmd_vel_request \
  -p speed:=0.08 \
  -p turn:=0.30
