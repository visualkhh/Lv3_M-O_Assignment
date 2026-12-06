#pragma once

#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/time.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace recycling_mission {

class Buffer {
 public:
  explicit Buffer(rclcpp::Node& node) : buffer_(node.get_clock()) {
    buffer_.setUsingDedicatedThread(true);
  }

  geometry_msgs::msg::TransformStamped lookup_transform(
      const std::string& target, const std::string& source) const {
    return buffer_.lookupTransform(target, source, tf2::TimePointZero,
                                   tf2::durationFromSec(0.1));
  }
  geometry_msgs::msg::TransformStamped lookup_transform(
      const std::string& target, const std::string& source,
      double stamp) const {
    return buffer_.lookupTransform(
        target, source,
        rclcpp::Time(static_cast<int64_t>(stamp * 1e9), RCL_ROS_TIME),
        tf2::durationFromSec(0.1));
  }
  geometry_msgs::msg::TransformStamped lookup_transform(
      const std::string& target, const std::string& source, double stamp,
      double timeout_s) const {
    return buffer_.lookupTransform(
        target, source,
        rclcpp::Time(static_cast<int64_t>(stamp * 1e9), RCL_ROS_TIME),
        tf2::durationFromSec(timeout_s));
  }
  bool can_transform(const std::string& target,
                     const std::string& source) const {
    return buffer_.canTransform(target, source, tf2::TimePointZero);
  }
  tf2_ros::Buffer& raw() { return buffer_; }

 private:
  tf2_ros::Buffer buffer_;
};

class TransformListener {
 public:
  TransformListener(Buffer& buffer, rclcpp::Node& node)
      : listener_(buffer.raw(), node, false) {}

 private:
  tf2_ros::TransformListener listener_;
};

}  // namespace recycling_mission
