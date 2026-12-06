#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>

#include <control_msgs/action/gripper_command.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit_msgs/action/move_group.hpp>
#include <moveit_msgs/msg/constraints.hpp>
#include <moveit_msgs/msg/joint_constraint.hpp>
#include <moveit_msgs/msg/motion_plan_request.hpp>
#include <moveit_msgs/msg/orientation_constraint.hpp>
#include <moveit_msgs/msg/planning_options.hpp>
#include <moveit_msgs/msg/position_constraint.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include "recycling_interfaces/action/move_group.hpp"

namespace {

using MoveGroupAction = recycling_interfaces::action::MoveGroup;
using MoveItAction = moveit_msgs::action::MoveGroup;
using GripperAction = control_msgs::action::GripperCommand;

class MoveGroupServer : public rclcpp::Node {
 public:
  MoveGroupServer() : Node("recycling_move_group") {
    moveit_action_ = declare_parameter("moveit_action", "/moveit/move_action");
    gripper_action_ =
        declare_parameter("gripper_action", "/gripper_controller/gripper_cmd");
    group_name_ = declare_parameter("group_name", "arm");
    tip_link_ = declare_parameter("tip_link", "end_effector_link");

    moveit_client_ =
        rclcpp_action::create_client<MoveItAction>(this, moveit_action_);
    gripper_client_ =
        rclcpp_action::create_client<GripperAction>(this, gripper_action_);

    server_ = rclcpp_action::create_server<MoveGroupAction>(
        this, "move_action",
        [](const rclcpp_action::GoalUUID&,
           std::shared_ptr<const MoveGroupAction::Goal>) {
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [](std::shared_ptr<rclcpp_action::ServerGoalHandle<MoveGroupAction>>) {
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](std::shared_ptr<rclcpp_action::ServerGoalHandle<MoveGroupAction>>
                   handle) {
          std::thread([this, handle] { execute(handle); }).detach();
        });
    RCLCPP_INFO(get_logger(),
                "recycling_move_group ready (moveit=%s, gripper=%s, group=%s)",
                moveit_action_.c_str(), gripper_action_.c_str(),
                group_name_.c_str());
  }

 private:
  void execute(
      const std::shared_ptr<rclcpp_action::ServerGoalHandle<MoveGroupAction>>&
          handle) {
    const auto goal = handle->get_goal();
    auto result = std::make_shared<MoveGroupAction::Result>();

    if (!moveit_client_->wait_for_action_server(std::chrono::seconds(5))) {
      result->error_code = 1;
      result->error_msg = "MoveIt action server unavailable: " + moveit_action_;
      handle->abort(result);
      return;
    }

    MoveItAction::Goal moveit_goal;
    auto& request = moveit_goal.request;
    request.group_name = group_name_;
    request.num_planning_attempts = 5;
    request.allowed_planning_time = 5.0;
    const double speed = std::clamp(goal->speed, 0.1, 1.0);
    request.max_velocity_scaling_factor = speed;
    request.max_acceleration_scaling_factor = speed;

    if (!goal->preset.empty()) {
      if (goal->preset != "home" && goal->preset != "stow") {
        result->error_code = 1;
        result->error_msg = "unknown preset: " + goal->preset;
        handle->abort(result);
        return;
      }
      add_joint_goal(request, {0.0, 0.0, 0.0, 0.0});
    } else if (!goal->joint_goal.empty()) {
      if (goal->joint_goal.size() != 4) {
        result->error_code = 1;
        result->error_msg = "joint_goal must have 4 values";
        handle->abort(result);
        return;
      }
      add_joint_goal(request, goal->joint_goal);
    } else {
      add_pose_goal(request, goal->target_pose);
    }

    moveit_goal.planning_options.plan_only = goal->plan_only;
    moveit_goal.planning_options.look_around = false;
    moveit_goal.planning_options.replan = false;

    auto goal_future = moveit_client_->async_send_goal(moveit_goal);
    if (goal_future.wait_for(std::chrono::seconds(5)) !=
        std::future_status::ready) {
      result->error_code = 1;
      result->error_msg = "MoveIt goal send timeout";
      handle->abort(result);
      return;
    }
    auto moveit_handle = goal_future.get();
    if (!moveit_handle) {
      result->error_code = 1;
      result->error_msg = "MoveIt goal rejected";
      handle->abort(result);
      return;
    }

    auto result_future = moveit_client_->async_get_result(moveit_handle);
    if (result_future.wait_for(std::chrono::seconds(30)) !=
        std::future_status::ready) {
      result->error_code = 1;
      result->error_msg = "MoveIt result timeout";
      handle->abort(result);
      return;
    }
    const auto wrapped = result_future.get();
    if (wrapped.result) {
      result->trajectory = wrapped.result->planned_trajectory.joint_trajectory;
      if (wrapped.result->error_code.val !=
          moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
        result->error_code = 1;
        result->error_msg = "MoveIt error " +
                            std::to_string(wrapped.result->error_code.val);
        handle->abort(result);
        return;
      }
    }

    if (goal->grip >= 0.0) {
      if (!apply_gripper(goal->grip, result->error_msg)) {
        result->error_code = 1;
        handle->abort(result);
        return;
      }
    }

    result->error_code = 0;
    result->error_msg.clear();
    handle->succeed(result);
  }

  void add_joint_goal(moveit_msgs::msg::MotionPlanRequest& request,
                      const std::vector<double>& positions) {
    moveit_msgs::msg::Constraints constraints;
    constraints.name = "goal";
    for (std::size_t i = 0; i < positions.size(); ++i) {
      moveit_msgs::msg::JointConstraint joint;
      joint.joint_name = "joint" + std::to_string(i + 1);
      joint.position = positions[i];
      joint.tolerance_above = 0.01;
      joint.tolerance_below = 0.01;
      joint.weight = 1.0;
      constraints.joint_constraints.push_back(joint);
    }
    request.goal_constraints.push_back(constraints);
  }

  void add_pose_goal(moveit_msgs::msg::MotionPlanRequest& request,
                     const geometry_msgs::msg::PoseStamped& target) {
    moveit_msgs::msg::Constraints constraints;
    constraints.name = "goal";

    moveit_msgs::msg::PositionConstraint position;
    position.header = target.header;
    position.link_name = tip_link_;
    position.constraint_region.primitives.resize(1);
    position.constraint_region.primitives[0].type =
        shape_msgs::msg::SolidPrimitive::SPHERE;
    position.constraint_region.primitives[0].dimensions = {0.01};
    position.constraint_region.primitive_poses.push_back(target.pose);
    position.weight = 1.0;
    constraints.position_constraints.push_back(position);

    moveit_msgs::msg::OrientationConstraint orientation;
    orientation.header = target.header;
    orientation.link_name = tip_link_;
    orientation.orientation = target.pose.orientation;
    orientation.absolute_x_axis_tolerance = 0.1;
    orientation.absolute_y_axis_tolerance = 0.1;
    orientation.absolute_z_axis_tolerance = 0.1;
    orientation.weight = 1.0;
    constraints.orientation_constraints.push_back(orientation);

    request.goal_constraints.push_back(constraints);
  }

  bool apply_gripper(double position, std::string& error) {
    if (!gripper_client_->wait_for_action_server(std::chrono::seconds(2))) {
      error = "gripper action server unavailable: " + gripper_action_;
      return false;
    }
    GripperAction::Goal goal;
    goal.command.position = position;
    goal.command.max_effort = 5.0;
    auto future = gripper_client_->async_send_goal(goal);
    if (future.wait_for(std::chrono::seconds(2)) != std::future_status::ready) {
      error = "gripper goal timeout";
      return false;
    }
    auto handle = future.get();
    if (!handle) {
      error = "gripper goal rejected";
      return false;
    }
    auto result_future = gripper_client_->async_get_result(handle);
    if (result_future.wait_for(std::chrono::seconds(5)) !=
        std::future_status::ready) {
      error = "gripper result timeout";
      return false;
    }
    return true;
  }

  std::string moveit_action_;
  std::string gripper_action_;
  std::string group_name_;
  std::string tip_link_;
  rclcpp_action::Client<MoveItAction>::SharedPtr moveit_client_;
  rclcpp_action::Client<GripperAction>::SharedPtr gripper_client_;
  rclcpp_action::Server<MoveGroupAction>::SharedPtr server_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MoveGroupServer>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
