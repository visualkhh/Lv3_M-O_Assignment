cmake_minimum_required(VERSION 3.25)
project(recycling_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/Recycle.action"
  "action/MoveGroup.action"
  "msg/KeyValue.msg"
  "msg/MapMarker.msg"
  "msg/MapMarkers.msg"
  DEPENDENCIES action_msgs builtin_interfaces geometry_msgs std_msgs trajectory_msgs)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
