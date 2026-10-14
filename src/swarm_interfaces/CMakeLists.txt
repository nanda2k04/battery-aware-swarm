cmake_minimum_required(VERSION 3.8)
project(swarm_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Base.msg"
  "msg/RobotState.msg"
  "msg/Task.msg"
  "msg/TaskAssignment.msg"
  "msg/TaskCompleted.msg"
  "msg/TaskReleased.msg"
  "msg/BatteryOverride.msg"
  "msg/SwarmEvent.msg"
  "msg/SwarmState.msg"
  "srv/AddTask.srv"
  DEPENDENCIES builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
