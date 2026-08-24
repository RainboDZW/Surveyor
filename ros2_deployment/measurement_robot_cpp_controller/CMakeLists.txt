cmake_minimum_required(VERSION 3.8)
project(measurement_robot_cpp_controller)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

set(GENERATED_DIR ${CMAKE_CURRENT_SOURCE_DIR}/src/generated)
add_library(slip_controller_generated STATIC
  ${GENERATED_DIR}/atan2.cpp
  ${GENERATED_DIR}/rt_nonfinite.cpp
  ${GENERATED_DIR}/slip_controller_core.cpp
  ${GENERATED_DIR}/slip_controller_core_data.cpp
  ${GENERATED_DIR}/slip_controller_core_initialize.cpp
  ${GENERATED_DIR}/slip_controller_core_terminate.cpp
)
target_include_directories(slip_controller_generated PUBLIC ${GENERATED_DIR})

add_executable(controller_node src/controller_node.cpp)
target_link_libraries(controller_node slip_controller_generated)
ament_target_dependencies(controller_node geometry_msgs rclcpp std_msgs)

install(TARGETS controller_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_package()
