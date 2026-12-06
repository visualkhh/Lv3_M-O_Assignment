#pragma once

#include <any>
#include <chrono>
#include <functional>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <typeinfo>
#include <utility>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "recycling_mission/node.hpp"

namespace recycling_mission {

enum class GoalStatus { Accepted, Succeeded, Canceled, Aborted };

struct ActionResult {
  GoalStatus status = GoalStatus::Accepted;
  std::any result;
};

template <class Action>
class ClientGoalHandle {
 public:
  using RosClient = rclcpp_action::Client<Action>;
  using RosGoalHandle = typename rclcpp_action::ClientGoalHandle<Action>;
  using WrappedResult = typename RosClient::WrappedResult;

  ClientGoalHandle(std::shared_ptr<RosClient> client,
                   std::shared_ptr<RosGoalHandle> handle,
                   std::shared_future<WrappedResult> result)
      : client_(std::move(client)),
        handle_(std::move(handle)),
        result_(std::move(result)) {}

  ActionResult result(double timeout_s) {
    if (result_.wait_for(std::chrono::duration<double>(timeout_s)) !=
        std::future_status::ready) {
      return {GoalStatus::Accepted, {}};
    }
    const WrappedResult wrapped = result_.get();
    GoalStatus status = GoalStatus::Aborted;
    if (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED) {
      status = GoalStatus::Succeeded;
    } else if (wrapped.code == rclcpp_action::ResultCode::CANCELED) {
      status = GoalStatus::Canceled;
    }
    std::any payload;
    if (wrapped.result) {
      payload = *wrapped.result;
    }
    return {status, std::move(payload)};
  }

  bool cancel() {
    if (!handle_) return false;
    auto future = client_->async_cancel_goal(handle_);
    return future.wait_for(std::chrono::seconds(1)) ==
           std::future_status::ready;
  }

 private:
  std::shared_ptr<RosClient> client_;
  std::shared_ptr<RosGoalHandle> handle_;
  std::shared_future<WrappedResult> result_;
};

template <class Action>
class ActionClient {
 public:
  ActionClient(Node& node, const std::string& name)
      : client_(rclcpp_action::create_client<Action>(&node, name)) {}

  std::shared_ptr<ClientGoalHandle<Action>> send_goal(
      const typename Action::Goal& goal) {
    if (!client_->wait_for_action_server(std::chrono::seconds(5))) {
      throw std::runtime_error("action server unavailable: " +
                               std::string(typeid(Action).name()));
    }
    auto future = client_->async_send_goal(goal);
    if (future.wait_for(std::chrono::seconds(5)) !=
        std::future_status::ready) {
      throw std::runtime_error("action goal send timeout");
    }
    auto handle = future.get();
    if (!handle) {
      throw std::runtime_error("action goal rejected");
    }
    auto result_future = client_->async_get_result(handle);
    return std::make_shared<ClientGoalHandle<Action>>(
        client_, handle, result_future);
  }

 private:
  std::shared_ptr<rclcpp_action::Client<Action>> client_;
};

template <class Action>
class ServerGoalHandle {
 public:
  using RosHandle = rclcpp_action::ServerGoalHandle<Action>;

  ServerGoalHandle(std::shared_ptr<RosHandle> handle,
                   typename Action::Goal goal)
      : handle_(std::move(handle)), goal_(std::move(goal)) {}

  const typename Action::Goal& goal() const { return goal_; }
  bool is_cancel_requested() const { return handle_->is_canceling(); }
  void publish_feedback(const typename Action::Feedback& feedback) {
    handle_->publish_feedback(
        std::make_shared<typename Action::Feedback>(feedback));
  }
  std::string goal_id() const { return "ros2-goal"; }

 private:
  std::shared_ptr<RosHandle> handle_;
  typename Action::Goal goal_;
};

template <class Action>
class ActionServer {
 public:
  using Execute =
      std::function<typename Action::Result(ServerGoalHandle<Action>&)>;
  using GoalCallback = std::function<bool(const typename Action::Goal&)>;

  ActionServer(Node& node, const std::string& name, Execute execute,
               GoalCallback goal_callback = {})
      : execute_(std::move(execute)),
        goal_callback_(std::move(goal_callback)) {
    server_ = rclcpp_action::create_server<Action>(
        &node, name,
        [this](const rclcpp_action::GoalUUID&,
               std::shared_ptr<const typename Action::Goal> goal) {
          if (goal_callback_ && !goal_callback_(*goal)) {
            return rclcpp_action::GoalResponse::REJECT;
          }
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [](std::shared_ptr<rclcpp_action::ServerGoalHandle<Action>>) {
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](std::shared_ptr<rclcpp_action::ServerGoalHandle<Action>> handle) {
          std::thread([this, handle] {
            ServerGoalHandle<Action> wrapped(handle, *handle->get_goal());
            typename Action::Result result = execute_(wrapped);
            auto ros_result =
                std::make_shared<typename Action::Result>(result);
            if (handle->is_canceling()) {
              handle->canceled(ros_result);
            } else {
              handle->succeed(ros_result);
            }
          }).detach();
        });
  }

  ~ActionServer() { server_.reset(); }

 private:
  Execute execute_;
  GoalCallback goal_callback_;
  typename rclcpp_action::Server<Action>::SharedPtr server_;
};

}  // namespace recycling_mission
