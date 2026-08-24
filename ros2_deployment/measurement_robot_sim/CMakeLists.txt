cmake_minimum_required(VERSION 3.8)
project(measurement_robot_sim)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(grid_map_core REQUIRED)
find_package(grid_map_msgs REQUIRED)
find_package(grid_map_ros REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(terrain_elevation_map src/terrain_elevation_map.cpp)
ament_target_dependencies(terrain_elevation_map
  geometry_msgs
  grid_map_core
  grid_map_msgs
  grid_map_ros
  nav_msgs
  rclcpp
  sensor_msgs
  std_msgs
)

install(TARGETS terrain_elevation_map
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  behavior_trees
  config
  launch
  meshes
  rviz
  urdf
  worlds
  DESTINATION share/${PROJECT_NAME}
)

# Keep static navigation maps inside the installed package so launch files do
# not depend on the directory from which `colcon build` was run.
install(DIRECTORY
  ${CMAKE_CURRENT_SOURCE_DIR}/../maps
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/slip_sensor_bridge.py
  scripts/slam_imu_velocity_fusion.py
  scripts/slip_event_logger.py
  scripts/test_motion.py
  scripts/validate_course.py
  scripts/magnetic_adhesion.py
  scripts/slope_scan_filter.py
  scripts/slope_state_anchor.py
  scripts/cartographer_slope_trajectory_manager.py
  scripts/persistent_occupancy_map.py
  scripts/nav2_cmd_vel_relay.py
  scripts/pipe_constrained_navigator.py
  scripts/crest_amcl_relocalizer.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/start_sim_slam.sh
  scripts/start_teleop.sh
  DESTINATION share/${PROJECT_NAME}/scripts
)

ament_package()
