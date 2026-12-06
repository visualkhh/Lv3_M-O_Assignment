cmake_minimum_required(VERSION 3.25)
project(recycling_mission LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(recycling_interfaces REQUIRED)

add_executable(recycling_mission_node
  src/main.cpp
  src/recycler.cpp
  src/perception.cpp
  src/mission.cpp
  src/util/json.cpp
  src/util/base64.cpp
  src/util/http.cpp)
target_include_directories(recycling_mission_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(recycling_mission_node PRIVATE
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  tf2_ros::tf2_ros
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${trajectory_msgs_TARGETS}
  ${controller_manager_msgs_TARGETS}
  ${nav2_msgs_TARGETS}
  recycling_interfaces::recycling_interfaces)
target_compile_options(recycling_mission_node PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS recycling_mission_node
  DESTINATION lib/${PROJECT_NAME})

ament_package()
