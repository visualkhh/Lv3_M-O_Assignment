#pragma once

#include <cstdio>
#include <string>

#include <rclcpp/rclcpp.hpp>

namespace recycling_mission {

class Logger {
 public:
  explicit Logger(rclcpp::Logger logger) : logger_(std::move(logger)) {}

  template <typename... Args>
  void info(const char* format, Args... args) {
    char buffer[4096];
    std::snprintf(buffer, sizeof(buffer), format, args...);
    RCLCPP_INFO(logger_, "%s", buffer);
  }
  template <typename... Args>
  void warn(const char* format, Args... args) {
    char buffer[4096];
    std::snprintf(buffer, sizeof(buffer), format, args...);
    RCLCPP_WARN(logger_, "%s", buffer);
  }
  template <typename... Args>
  void error(const char* format, Args... args) {
    char buffer[4096];
    std::snprintf(buffer, sizeof(buffer), format, args...);
    RCLCPP_ERROR(logger_, "%s", buffer);
  }
  template <typename... Args>
  void debug(const char* format, Args... args) {
    char buffer[4096];
    std::snprintf(buffer, sizeof(buffer), format, args...);
    RCLCPP_DEBUG(logger_, "%s", buffer);
  }

 private:
  rclcpp::Logger logger_;
};

}  // namespace recycling_mission
