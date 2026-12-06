#pragma once

#include <cmath>
#include <cstdint>
#include <string>
#include <utility>

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include "recycling_mission/action_types.hpp"

namespace recycling_mission {

inline builtin_interfaces::msg::Time to_ros_time(double seconds) {
  builtin_interfaces::msg::Time value;
  const double whole = std::floor(seconds);
  auto nanosec = static_cast<std::int64_t>(std::llround((seconds - whole) * 1e9));
  auto sec = static_cast<std::int64_t>(whole);
  if (nanosec >= 1000000000) {
    nanosec -= 1000000000;
    ++sec;
  }
  value.sec = static_cast<std::int32_t>(sec);
  value.nanosec = static_cast<std::uint32_t>(nanosec);
  return value;
}

inline double from_ros_time(const builtin_interfaces::msg::Time& value) {
  return static_cast<double>(value.sec) +
         static_cast<double>(value.nanosec) * 1e-9;
}


inline geometry_msgs::msg::Point point(double x, double y, double z) {
  geometry_msgs::msg::Point value;
  value.x = x;
  value.y = y;
  value.z = z;
  return value;
}
inline geometry_msgs::msg::Vector3 vec3(double x, double y, double z) {
  geometry_msgs::msg::Vector3 value;
  value.x = x;
  value.y = y;
  value.z = z;
  return value;
}
inline geometry_msgs::msg::Quaternion quat(double x, double y, double z,
                                           double w) {
  geometry_msgs::msg::Quaternion value;
  value.x = x;
  value.y = y;
  value.z = z;
  value.w = w;
  return value;
}
inline geometry_msgs::msg::Twist twist(const geometry_msgs::msg::Vector3& linear,
                                       const geometry_msgs::msg::Vector3& angular) {
  geometry_msgs::msg::Twist value;
  value.linear = linear;
  value.angular = angular;
  return value;
}
inline geometry_msgs::msg::Pose pose(const geometry_msgs::msg::Point& position,
                                     const geometry_msgs::msg::Quaternion& orientation) {
  geometry_msgs::msg::Pose value;
  value.position = position;
  value.orientation = orientation;
  return value;
}
inline geometry_msgs::msg::Transform transform(
    const geometry_msgs::msg::Vector3& translation,
    const geometry_msgs::msg::Quaternion& rotation) {
  geometry_msgs::msg::Transform value;
  value.translation = translation;
  value.rotation = rotation;
  return value;
}
inline std_msgs::msg::String string_msg(std::string data) {
  std_msgs::msg::String value;
  value.data = std::move(data);
  return value;
}
inline recycling_interfaces::msg::KeyValue key_value(std::string key,
                                                          std::string value) {
  recycling_interfaces::msg::KeyValue item;
  item.key = std::move(key);
  item.value = std::move(value);
  return item;
}

}  // namespace recycling_mission
