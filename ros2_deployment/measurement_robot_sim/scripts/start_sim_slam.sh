#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
SCRIPT_PATH="$(readlink -f "${BASH_SOURCE[0]}")"
PACKAGE_DIR="$(cd "$(dirname "${SCRIPT_PATH}")/.." && pwd)"
WORKSPACE_DIR="$(cd "${PACKAGE_DIR}/.." && pwd)"
source "${WORKSPACE_DIR}/install/setup.bash"
export ROS_DOMAIN_ID=25
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
GUI=${GUI:-true}
START_SLAM=${START_SLAM:-true}
START_RVIZ=${START_RVIZ:-true}
ros2 launch measurement_robot_sim sim_slam.launch.py \
  gui:=${GUI} start_slam:=${START_SLAM} start_rviz:=${START_RVIZ} "$@"
