#pragma once

#include <rclcpp/qos.hpp>

namespace recycling_mission {

inline const rclcpp::QoS QOS_DEFAULT = rclcpp::QoS(10);
inline const rclcpp::QoS QOS_SENSOR_DATA = rclcpp::QoS(5).best_effort();
inline const rclcpp::QoS QOS_LATCHED = rclcpp::QoS(1).transient_local();

}  // namespace recycling_mission
