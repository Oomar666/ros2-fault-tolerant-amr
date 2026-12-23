cmake_minimum_required(VERSION 3.8)
project(robot_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/FaultSpec.msg"
  "msg/ActiveFaults.msg"
  "msg/SensorHealth.msg"
  "msg/HealthStatus.msg"
  "msg/RecoveryDirective.msg"
  "msg/MissionStatus.msg"
  "srv/InjectFault.srv"
  "srv/ClearFault.srv"
  "srv/RunFaultScenario.srv"
  DEPENDENCIES builtin_interfaces std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
