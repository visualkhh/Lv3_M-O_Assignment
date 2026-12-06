#pragma once

#include <controller_manager_msgs/srv/switch_controller.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <recycling_interfaces/action/move_group.hpp>
#include <recycling_interfaces/action/recycle.hpp>
#include <recycling_interfaces/msg/key_value.hpp>
#include <recycling_interfaces/msg/map_marker.hpp>
#include <recycling_interfaces/msg/map_markers.hpp>

namespace recycling_mission {

inline constexpr const char* MOVE_ACTION = "move_action";
inline constexpr const char* NAVIGATE_TO_POSE_ACTION = "navigate_to_pose";

inline constexpr int MOVE_RESULT_NONE = 0;
inline constexpr int MOVE_RESULT_CONTROLLER_FAILED = 4;

}  // namespace recycling_mission
