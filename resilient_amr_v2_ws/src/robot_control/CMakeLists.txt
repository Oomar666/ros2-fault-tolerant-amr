cmake_minimum_required(VERSION 3.8)
project(robot_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(robot_interfaces REQUIRED)

add_executable(safety_supervisor_node src/safety_supervisor_node.cpp)
ament_target_dependencies(safety_supervisor_node
  rclcpp
  geometry_msgs
  std_msgs
  std_srvs
  lifecycle_msgs
  diagnostic_msgs
  robot_interfaces
)

add_executable(ekf_sensor_gate_node src/ekf_sensor_gate_node.cpp)
ament_target_dependencies(ekf_sensor_gate_node
  rclcpp
  nav_msgs
  sensor_msgs
  diagnostic_msgs
  robot_interfaces
)

install(TARGETS safety_supervisor_node ekf_sensor_gate_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
