cmake_minimum_required(VERSION 3.25)
project(recycling_move_group LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(recycling_interfaces REQUIRED)

add_executable(recycling_move_group_node src/move_group_server.cpp)
target_link_libraries(recycling_move_group_node PRIVATE
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${moveit_msgs_TARGETS}
  ${control_msgs_TARGETS}
  ${trajectory_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${shape_msgs_TARGETS}
  recycling_interfaces::recycling_interfaces)
target_compile_options(recycling_move_group_node PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS recycling_move_group_node DESTINATION lib/${PROJECT_NAME})
ament_package()
