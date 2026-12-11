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

#include <dlfcn.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

#include "p3_capture_hardware/turtlebot3_manipulation_system.hpp"

namespace robotis
{
namespace p3_capture_hardware
{
auto logger = rclcpp::get_logger("p3_capture_hardware");

namespace
{
bool flag(const std::unordered_map<std::string, std::string> & p, const std::string & key)
{
  const auto it = p.find(key);
  if (it == p.end()) {return false;}
  if (it->second == "true") {return true;}
  if (it->second == "false") {return false;}
  throw std::invalid_argument(key + " must be 'true' or 'false', got '" + it->second + "'");
}
std::string so_path()
{
  Dl_info info{};
  return dladdr(reinterpret_cast<void *>(&so_path), &info) && info.dli_fname ? info.dli_fname : "unknown";
}
}  // namespace

void TurtleBot3ManipulationSystemHardware::arm_torque_off_unless_kept(const char * where)
{
  if (keep_arm_torque_on_deactivate_) {
    RCLCPP_WARN(logger, "%s: arm torque kept ON (keep_arm_torque_on_deactivate=true); wheels OFF", where);
    return;
  }
  opencr_->joints_torque(opencr::OFF);
}
hardware_interface::CallbackReturn TurtleBot3ManipulationSystemHardware::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (
    hardware_interface::SystemInterface::on_init(params) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  id_ = stoi(info_.hardware_parameters["opencr_id"]);
  usb_port_ = info_.hardware_parameters["opencr_usb_port"];
  baud_rate_ = stoi(info_.hardware_parameters["opencr_baud_rate"]);
  heartbeat_ = 0;
  try {
    keep_arm_torque_on_deactivate_ = flag(info_.hardware_parameters, "keep_arm_torque_on_deactivate");
    require_arm_inside_limits_ = flag(info_.hardware_parameters, "require_arm_inside_limits");
  } catch (const std::exception & e) {
    RCLCPP_FATAL(logger, "%s", e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
  // Lv3 L3-16 (b): read()/export use joints[2..5] as arm joint1..4 (effort, position). Fix that order by name.
  {
    const char * arm_names[4] = {"joint1", "joint2", "joint3", "joint4"};
    if (info_.joints.size() < 6) {
      RCLCPP_FATAL(logger, "P3_CAPTURE joint order: expected >= 6 joints, got %zu", info_.joints.size());
      return hardware_interface::CallbackReturn::ERROR;
    }
    for (size_t k = 0; k < 4; k++) {
      if (info_.joints[2 + k].name != arm_names[k]) {
        RCLCPP_FATAL(
          logger, "P3_CAPTURE joint order: joints[%zu]=%s, expected %s", 2 + k,
          info_.joints[2 + k].name.c_str(), arm_names[k]);
        return hardware_interface::CallbackReturn::ERROR;
      }
    }
    RCLCPP_WARN(logger, "P3_CAPTURE joint order ok: joints[2..5]=joint1..joint4");
  }
  RCLCPP_WARN(
    logger, "P3_CAPTURE_PLUGIN so=%s keep_arm_torque_on_deactivate=%s require_arm_inside_limits=%s",
    so_path().c_str(), keep_arm_torque_on_deactivate_ ? "true" : "false",
    require_arm_inside_limits_ ? "true" : "false");

  joints_acceleration_[0] = stoi(info_.hardware_parameters["dxl_joints_profile_acceleration"]);
  joints_acceleration_[1] = stoi(info_.hardware_parameters["dxl_joints_profile_acceleration"]);
  joints_acceleration_[2] = stoi(info_.hardware_parameters["dxl_joints_profile_acceleration"]);
  joints_acceleration_[3] = stoi(info_.hardware_parameters["dxl_joints_profile_acceleration"]);

  joints_velocity_[0] = stoi(info_.hardware_parameters["dxl_joints_profile_velocity"]);
  joints_velocity_[1] = stoi(info_.hardware_parameters["dxl_joints_profile_velocity"]);
  joints_velocity_[2] = stoi(info_.hardware_parameters["dxl_joints_profile_velocity"]);
  joints_velocity_[3] = stoi(info_.hardware_parameters["dxl_joints_profile_velocity"]);

  gripper_acceleration_ = stoi(info_.hardware_parameters["dxl_gripper_profile_acceleration"]);
  gripper_velocity_ = stoi(info_.hardware_parameters["dxl_gripper_profile_velocity"]);

  opencr_ = std::make_unique<OpenCR>(id_);
  if (opencr_->open_port(usb_port_)) {
    RCLCPP_INFO(logger, "Succeeded to open port");
  } else {
    RCLCPP_FATAL(logger, "Failed to open port");
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (opencr_->set_baud_rate(baud_rate_)) {
    RCLCPP_INFO(logger, "Succeeded to set baudrate");
  } else {
    RCLCPP_FATAL(logger, "Failed to set baudrate");
    return hardware_interface::CallbackReturn::ERROR;
  }

  int32_t model_number = opencr_->ping();
  RCLCPP_INFO(logger, "OpenCR Model Number %d", model_number);

  if (opencr_->is_connect_manipulator()) {
    RCLCPP_INFO(logger, "Connected manipulator");
  } else {
    RCLCPP_FATAL(logger, "Not connected manipulator");
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (opencr_->is_connect_wheels()) {
    RCLCPP_INFO(logger, "Connected wheels");
  } else {
    RCLCPP_FATAL(logger, "Not connected wheels");
    return hardware_interface::CallbackReturn::ERROR;
  }

  dxl_wheel_commands_.resize(2, 0.0);

  dxl_joint_commands_.resize(4, 0.0);
  dxl_joint_commands_[0] = 0.0;
  dxl_joint_commands_[1] = -1.05;
  dxl_joint_commands_[2] = 1.05;
  dxl_joint_commands_[3] = 0.0;

  dxl_gripper_commands_.resize(2, 0.0);

  dxl_positions_.resize(info_.joints.size(), 0.0);
  dxl_velocities_.resize(info_.joints.size(), 0.0);
  dxl_efforts_.resize(info_.joints.size(), 0.0);

  opencr_sensor_states_.resize(
    info_.sensors[0].state_interfaces.size() +
    info_.sensors[1].state_interfaces.size(),
    0.0);

  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
TurtleBot3ManipulationSystemHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (uint8_t i = 0; i < info_.joints.size(); i++) {
    state_interfaces.emplace_back(
      hardware_interface::StateInterface(
        info_.joints[i].name, hardware_interface::HW_IF_POSITION, &dxl_positions_[i]));
    state_interfaces.emplace_back(
      hardware_interface::StateInterface(
        info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &dxl_velocities_[i]));
    if (i >= 2 && i <= 5) {  // arm joint1..4 only (state only; no command interface added)
      state_interfaces.emplace_back(
        hardware_interface::StateInterface(
          info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &dxl_efforts_[i]));
    }
  }

  for (uint8_t i = 0, k = 0; i < info_.sensors.size(); i++) {
    for (uint8_t j = 0; j < info_.sensors[i].state_interfaces.size(); j++) {
      state_interfaces.emplace_back(
        hardware_interface::StateInterface(
          info_.sensors[i].name,
          info_.sensors[i].state_interfaces[j].name,
          &opencr_sensor_states_[k++])
      );
    }
  }

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface>
TurtleBot3ManipulationSystemHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;

  command_interfaces.emplace_back(
    hardware_interface::CommandInterface(
      info_.joints[0].name, hardware_interface::HW_IF_VELOCITY, &dxl_wheel_commands_[0]));
  command_interfaces.emplace_back(
    hardware_interface::CommandInterface(
      info_.joints[1].name, hardware_interface::HW_IF_VELOCITY, &dxl_wheel_commands_[1]));

  command_interfaces.emplace_back(
    hardware_interface::CommandInterface(
      info_.joints[2].name, hardware_interface::HW_IF_POSITION, &dxl_joint_commands_[0]));
  command_interfaces.emplace_back(
    hardware_interface::CommandInterface(
      info_.joints[3].name, hardware_interface::HW_IF_POSITION, &dxl_joint_commands_[1]));
  command_interfaces.emplace_back(
    hardware_interface::CommandInterface(
      info_.joints[4].name, hardware_interface::HW_IF_POSITION, &dxl_joint_commands_[2]));
  command_interfaces.emplace_back(
    hardware_interface::CommandInterface(
      info_.joints[5].name, hardware_interface::HW_IF_POSITION, &dxl_joint_commands_[3]));

  command_interfaces.emplace_back(
    hardware_interface::CommandInterface(
      info_.joints[6].name, hardware_interface::HW_IF_POSITION, &dxl_gripper_commands_[0]));

  return command_interfaces;
}

hardware_interface::CallbackReturn TurtleBot3ManipulationSystemHardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(logger, "Ready for start");
  opencr_->send_heartbeat(heartbeat_++);

  RCLCPP_INFO(logger, "Wait for IMU re-calibration");
  opencr_->imu_recalibration();
  rclcpp::sleep_for(std::chrono::seconds(3));

  if (!opencr_->read_all()) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  const auto positions = opencr_->get_joint_positions();
  if (require_arm_inside_limits_) {
    for (size_t i = 0; i < 4; i++) {
      const auto & name = info_.joints[i + 2].name;
      const auto it = info_.limits.find(name);
      if (it == info_.limits.end() || !it->second.has_position_limits ||
        !(positions[i] >= it->second.min_position && positions[i] <= it->second.max_position))
      {
        RCLCPP_FATAL(
          logger, "Refuse activation: %s present %.5f outside capture limits [%.5f, %.5f]",
          name.c_str(), positions[i],
          it == info_.limits.end() ? NAN : it->second.min_position,
          it == info_.limits.end() ? NAN : it->second.max_position);
        opencr_->wheels_torque(opencr::OFF);
        arm_torque_off_unless_kept("on_activate refused");
        return hardware_interface::CallbackReturn::ERROR;
      }
    }
    // L3-04 (iii): gripper must be inside its URDF range, else enforce_command_limits would drop gripper_controller
    const double grip = opencr_->get_gripper_position();
    const auto & gname = info_.joints[6].name;
    const auto git = info_.limits.find(gname);
    if (git == info_.limits.end() || !git->second.has_position_limits ||
      !(grip >= git->second.min_position && grip <= git->second.max_position))
    {
      RCLCPP_FATAL(logger, "Refuse activation: %s present %.4f m outside its limits", gname.c_str(), grip);
      opencr_->wheels_torque(opencr::OFF);
      arm_torque_off_unless_kept("on_activate refused");
      return hardware_interface::CallbackReturn::ERROR;
    }
  }
  std::copy_n(positions.begin(), 4, dxl_joint_commands_.begin());
  dxl_gripper_commands_[0] = opencr_->get_gripper_position();
  std::fill(dxl_wheel_commands_.begin(), dxl_wheel_commands_.end(), 0.0);
  RCLCPP_INFO(logger, "Joints and wheels torque ON");
  if (!opencr_->set_wheel_velocities(dxl_wheel_commands_) ||
      !opencr_->set_joint_positions(dxl_joint_commands_) ||
      !opencr_->set_gripper_position(dxl_gripper_commands_[0]) ||
      !opencr_->joints_torque(opencr::ON) || !opencr_->wheels_torque(opencr::ON)) {
    opencr_->wheels_torque(opencr::OFF);
    arm_torque_off_unless_kept("on_activate failed");
    return hardware_interface::CallbackReturn::ERROR;
  }
  active_ = true;
  sent_once_ = false;  // 활성화 뒤 첫 write()는 heartbeat·팔·그리퍼를 모두 보냄

  opencr_->send_heartbeat(heartbeat_++);
  RCLCPP_INFO(logger, "Set profile acceleration and velocity to joints");
  opencr_->set_joint_profile_acceleration(joints_acceleration_);
  opencr_->set_joint_profile_velocity(joints_velocity_);

  RCLCPP_INFO(logger, "Set profile acceleration and velocity to gripper");
  opencr_->set_gripper_profile_acceleration(gripper_acceleration_);
  opencr_->set_gripper_profile_velocity(gripper_velocity_);

  RCLCPP_INFO(logger, "Set goal current value to gripper");
  opencr_->set_gripper_current();

  RCLCPP_INFO(logger, "System starting");
  opencr_->play_sound(opencr::SOUND::ASCENDING);

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn TurtleBot3ManipulationSystemHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!active_) {
    return hardware_interface::CallbackReturn::SUCCESS;
  }
  RCLCPP_INFO(logger, "Ready for stop");
  opencr_->set_wheel_velocities({0.0, 0.0});
  opencr_->wheels_torque(opencr::OFF);
  arm_torque_off_unless_kept("on_deactivate");
  opencr_->play_sound(opencr::SOUND::DESCENDING);

  active_ = false;
  RCLCPP_INFO(logger, "System stopped");

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn TurtleBot3ManipulationSystemHardware::on_error(
  const rclcpp_lifecycle::State & state)
{
  return on_deactivate(state);
}

hardware_interface::return_type TurtleBot3ManipulationSystemHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  RCLCPP_INFO_ONCE(logger, "Start to read wheels and manipulator states");

  if (opencr_->read_all() == false) {
    RCLCPP_ERROR(logger, "OpenCR feedback lost");
    return hardware_interface::return_type::ERROR;
  }

  const auto wheel_positions = opencr_->get_wheel_positions();
  const auto wheel_velocities = opencr_->get_wheel_velocities();
  const auto arm_positions = opencr_->get_joint_positions();
  const auto arm_velocities = opencr_->get_joint_velocities();
  std::copy(wheel_positions.begin(), wheel_positions.end(), dxl_positions_.begin());
  std::copy(wheel_velocities.begin(), wheel_velocities.end(), dxl_velocities_.begin());
  std::copy(arm_positions.begin(), arm_positions.end(), dxl_positions_.begin() + 2);
  std::copy(arm_velocities.begin(), arm_velocities.end(), dxl_velocities_.begin() + 2);
  for (uint8_t k = 0; k < 4; k++) {  // XM430 present current: int16, 2.69 mA/unit (addresses 264..271)
    dxl_efforts_[2 + k] = 2.69 * static_cast<double>(opencr_->get_data<int16_t>(
      static_cast<uint16_t>(opencr_control_table.present_current_joint_1.address + 2 * k), 2));
  }

  dxl_positions_[6] = opencr_->get_gripper_position();
  dxl_velocities_[6] = opencr_->get_gripper_velocity();

  dxl_positions_[7] = opencr_->get_gripper_position();
  dxl_velocities_[7] = opencr_->get_gripper_velocity();

  opencr_sensor_states_[0] = opencr_->get_imu().orientation.x;
  opencr_sensor_states_[1] = opencr_->get_imu().orientation.y;
  opencr_sensor_states_[2] = opencr_->get_imu().orientation.z;
  opencr_sensor_states_[3] = opencr_->get_imu().orientation.w;

  opencr_sensor_states_[4] = opencr_->get_imu().angular_velocity.x;
  opencr_sensor_states_[5] = opencr_->get_imu().angular_velocity.y;
  opencr_sensor_states_[6] = opencr_->get_imu().angular_velocity.z;

  opencr_sensor_states_[7] = opencr_->get_imu().linear_acceleration.x;
  opencr_sensor_states_[8] = opencr_->get_imu().linear_acceleration.y;
  opencr_sensor_states_[9] = opencr_->get_imu().linear_acceleration.z;

  opencr_sensor_states_[10] = opencr_->get_battery().voltage;
  opencr_sensor_states_[11] = opencr_->get_battery().percentage;
  opencr_sensor_states_[12] = opencr_->get_battery().design_capacity;
  opencr_sensor_states_[13] = opencr_->get_battery().present;

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type TurtleBot3ManipulationSystemHardware::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  RCLCPP_INFO_ONCE(logger, "Start to write wheels and manipulator commands");
  // OpenCR 왕복 1번 ≈ 펌웨어 루프 1바퀴(약 26 ms) → 바뀐 것만 보내 왕복 수를 줄임(원래 매 주기 6번 ≈ 156 ms)
  constexpr auto kHeartbeatPeriod = std::chrono::milliseconds(100);   // 펌웨어 HEARTBEAT_TIMEOUT_MS 500
  constexpr auto kArmRefreshPeriod = std::chrono::milliseconds(1000);  // 연결 끊긴 사이 무시된 목표 다시 보냄
  constexpr double kSameTol = 1e-6;
  const auto now = std::chrono::steady_clock::now();
  const bool first = !sent_once_;

  if (first || now - last_heartbeat_t_ >= kHeartbeatPeriod) {
    opencr_->send_heartbeat(heartbeat_++);
    last_heartbeat_t_ = now;
  }

  if (opencr_->set_wheel_velocities(dxl_wheel_commands_) == false) {
    RCLCPP_ERROR(logger, "Can't control wheels");
    return hardware_interface::return_type::ERROR;
  }

  const bool refresh = first || now - last_arm_refresh_t_ >= kArmRefreshPeriod;
  bool joints_changed = last_joint_commands_.size() != dxl_joint_commands_.size();
  for (size_t i = 0; !joints_changed && i < dxl_joint_commands_.size(); i++) {
    joints_changed = std::abs(dxl_joint_commands_[i] - last_joint_commands_[i]) > kSameTol;
  }
  if (refresh || joints_changed) {
    if (opencr_->set_joint_positions(dxl_joint_commands_) == false) {
      RCLCPP_ERROR(logger, "Can't control joints");
      return hardware_interface::return_type::ERROR;
    }
    last_joint_commands_ = dxl_joint_commands_;
  }

  if (refresh || std::abs(dxl_gripper_commands_[0] - last_gripper_command_) > kSameTol) {
    if (opencr_->set_gripper_position(dxl_gripper_commands_[0]) == false) {
      RCLCPP_ERROR(logger, "Can't control gripper");
      return hardware_interface::return_type::ERROR;
    }
    last_gripper_command_ = dxl_gripper_commands_[0];
  }

  if (refresh) {
    last_arm_refresh_t_ = now;
  }
  sent_once_ = true;
  return hardware_interface::return_type::OK;
}
}  // namespace p3_capture_hardware
}  // namespace robotis

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  robotis::p3_capture_hardware::TurtleBot3ManipulationSystemHardware,
  hardware_interface::SystemInterface)
