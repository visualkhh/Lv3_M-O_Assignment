// Copyright 2022 ROBOTIS CO., LTD.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// Author: Darby Lim

#ifndef P3_CAPTURE_HARDWARE__TURTLEBOT3_MANIPULATION_SYSTEM_HPP_
#define P3_CAPTURE_HARDWARE__TURTLEBOT3_MANIPULATION_SYSTEM_HPP_

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "p3_capture_hardware/opencr.hpp"
#include "p3_capture_hardware/visibility_control.h"

namespace robotis
{
namespace p3_capture_hardware
{
class TurtleBot3ManipulationSystemHardware
  : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(TurtleBot3ManipulationSystemHardware);

  P3_CAPTURE_HARDWARE_PUBLIC
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  P3_CAPTURE_HARDWARE_PUBLIC
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  P3_CAPTURE_HARDWARE_PUBLIC
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  P3_CAPTURE_HARDWARE_PUBLIC
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  P3_CAPTURE_HARDWARE_PUBLIC
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  P3_CAPTURE_HARDWARE_PUBLIC
  hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State & state) override;

  P3_CAPTURE_HARDWARE_PUBLIC
  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  P3_CAPTURE_HARDWARE_PUBLIC
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  uint8_t id_;
  std::string usb_port_;
  uint32_t baud_rate_;
  uint8_t heartbeat_;
  bool active_{false};
  bool keep_arm_torque_on_deactivate_{false};  // capture overlay only (default false = original behaviour)
  bool require_arm_inside_limits_{false};       // refuse activation if present arm position is outside info_.limits
  void arm_torque_off_unless_kept(const char * where);

  // write() 줄이기: OpenCR 왕복 1번이 약 26 ms(펌웨어 루프)라 매 주기 6번 쓰면 약 156 ms.
  // heartbeat는 kHeartbeatPeriod마다(펌웨어 제한 500 ms), 팔·그리퍼는 값이 바뀌었거나 kArmRefreshPeriod마다만.
  // 바퀴는 매 주기(끊기면 펌웨어가 0으로 만듦).
  using SteadyTime = std::chrono::steady_clock::time_point;
  bool sent_once_{false};
  SteadyTime last_heartbeat_t_{};
  SteadyTime last_arm_refresh_t_{};
  std::vector<double> last_joint_commands_;
  double last_gripper_command_{0.0};

  std::array<int32_t, 4> joints_acceleration_;
  std::array<int32_t, 4> joints_velocity_;

  int32_t gripper_acceleration_;
  int32_t gripper_velocity_;

  std::unique_ptr<OpenCR> opencr_;

  std::vector<double> dxl_wheel_commands_;
  std::vector<double> dxl_joint_commands_;
  std::vector<double> dxl_gripper_commands_;

  std::vector<double> dxl_positions_;
  std::vector<double> dxl_velocities_;
  // overlay v2 (C7): arm joint1..4 present current [mA] from the read_all() buffer (no extra bus transaction)
  std::vector<double> dxl_efforts_;

  std::vector<double> opencr_sensor_states_;
};
}  // namespace p3_capture_hardware
}  // namespace robotis
#endif  // P3_CAPTURE_HARDWARE__TURTLEBOT3_MANIPULATION_SYSTEM_HPP_
