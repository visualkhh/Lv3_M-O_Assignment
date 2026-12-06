#pragma once

#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "recycling_mission/log.hpp"
#include "recycling_mission/qos.hpp"

namespace recycling_mission {

template <class T>
class Subscription {
 public:
  Subscription() = default;
  explicit Subscription(typename rclcpp::Subscription<T>::SharedPtr ptr)
      : ptr_(std::move(ptr)) {}

 private:
  typename rclcpp::Subscription<T>::SharedPtr ptr_;
};

class Node : public rclcpp::Node {
 public:
  explicit Node(const std::string& name)
      : rclcpp::Node(name), logger_(get_logger()) {}

  double now() const { return get_clock()->now().seconds(); }
  void shutdown() {}
  Logger& logger() { return logger_; }

  template <class T>
  void publish(const std::string& topic, const T& message,
               const rclcpp::QoS& qos = QOS_DEFAULT) {
    auto publisher = publisher_for<T>(topic, qos);
    publisher->publish(message);
  }

  template <class T>
  Subscription<T> subscribe(const std::string& topic,
                            std::function<void(const T&)> callback,
                            const rclcpp::QoS& qos = QOS_DEFAULT) {
    auto subscription = this->create_subscription<T>(
        topic, qos,
        [callback = std::move(callback)](const typename T::SharedPtr message) {
          callback(*message);
        });
    subscriptions_.push_back(subscription);
    return Subscription<T>(subscription);
  }

  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr make_trigger_service(
      const std::string& name,
      std::function<std_srvs::srv::Trigger::Response(
          const std_srvs::srv::Trigger::Request&)> handler) {
    auto service = this->create_service<std_srvs::srv::Trigger>(
        name,
        [handler = std::move(handler)](
            const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
            std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          *response = handler(*request);
        });
    services_.push_back(service);
    return service;
  }

 private:
  template <class T>
  typename rclcpp::Publisher<T>::SharedPtr publisher_for(
      const std::string& topic, const rclcpp::QoS& qos) {
    const auto found = publishers_.find(topic);
    if (found != publishers_.end()) {
      return std::static_pointer_cast<rclcpp::Publisher<T>>(found->second);
    }
    auto publisher = this->create_publisher<T>(topic, qos);
    publishers_.emplace(topic, publisher);
    return publisher;
  }

  Logger logger_;
  std::unordered_map<std::string, rclcpp::PublisherBase::SharedPtr> publishers_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  std::vector<rclcpp::ServiceBase::SharedPtr> services_;
};

}  // namespace recycling_mission
