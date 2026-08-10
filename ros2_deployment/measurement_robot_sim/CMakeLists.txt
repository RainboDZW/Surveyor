cmake_minimum_required(VERSION 3.8)
project(measurement_robot_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  config
  launch
  meshes
  rviz
  urdf
  worlds
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/slip_sensor_bridge.py
  scripts/slam_imu_velocity_fusion.py
  scripts/slip_event_logger.py
  scripts/test_motion.py
  scripts/validate_course.py
  scripts/magnetic_adhesion.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/start_sim_slam.sh
  scripts/start_teleop.sh
  DESTINATION share/${PROJECT_NAME}/scripts
)

ament_package()
