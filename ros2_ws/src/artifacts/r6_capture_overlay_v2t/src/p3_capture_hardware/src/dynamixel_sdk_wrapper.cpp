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

#include "p3_capture_hardware/dynamixel_sdk_wrapper.hpp"

#include <algorithm>
#include <iostream>
#include <string>

#include "dynamixel_sdk/port_handler_linux.h"

namespace robotis
{
namespace p3_capture_hardware
{
namespace
{
// SDK 기본 대기는 약 34 ms(LATENCY_TIMER*2+2)인데 OpenCR 응답은 평소 약 26 ms → 조금만 늦어도 실패로 처리됐다.
// 응답이 오면 바로 끝나므로 평소 속도는 같고, 늦을 때만 더 기다린다. 펌웨어 heartbeat 500 ms보다 짧게 둔다.
constexpr double kMinReplyWaitMs = 150.0;

class PatientPortHandler : public dynamixel::PortHandlerLinux
{
public:
  explicit PatientPortHandler(const char * name)
  : dynamixel::PortHandlerLinux(name) {}
  void setPacketTimeout(uint16_t /*packet_length*/) override
  {
    dynamixel::PortHandlerLinux::setPacketTimeout(kMinReplyWaitMs);
  }
  void setPacketTimeout(double msec) override
  {
    dynamixel::PortHandlerLinux::setPacketTimeout(std::max(msec, kMinReplyWaitMs));
  }
};
}  // namespace

DynamixelSDKWrapper::DynamixelSDKWrapper(const uint8_t & id)
: id_(id)
{
}

DynamixelSDKWrapper::~DynamixelSDKWrapper()
{
  if (port_handler_) {
    port_handler_->closePort();
    delete port_handler_;
  }
}

inline void error_print(const char * log)
{
  std::cerr << "\033[1;31m[ERROR] [DynamixelSDKWrapper] " << log << "\033[0m" << std::endl;
}

bool DynamixelSDKWrapper::open_port(const std::string & usb_port)
{
  port_handler_ = new PatientPortHandler(usb_port.c_str());
  return port_handler_->openPort();
}

bool DynamixelSDKWrapper::set_baud_rate(const uint32_t & baud_rate)
{
  packet_handler_ = dynamixel::PacketHandler::getPacketHandler(2.0);
  return port_handler_->setBaudRate(baud_rate);
}

uint16_t DynamixelSDKWrapper::ping()
{
  std::lock_guard<std::mutex> lock(sdk_handler_m_);

  int32_t dxl_comm_result = COMM_RX_FAIL;
  uint8_t dxl_error = 0;

  uint16_t model_number = 0;
  dxl_comm_result = packet_handler_->ping(port_handler_, id_, &model_number, &dxl_error);

  if (dxl_comm_result != COMM_SUCCESS) {
    error_print(packet_handler_->getTxRxResult(dxl_comm_result));
  } else if (dxl_error != 0) {
    error_print(packet_handler_->getRxPacketError(dxl_error));
  }

  return model_number;
}

bool DynamixelSDKWrapper::read(
  const uint16_t & address,
  const uint16_t & length,
  uint8_t * data)
{
  std::lock_guard<std::mutex> lock(sdk_handler_m_);

  int32_t dxl_comm_result = COMM_RX_FAIL;
  uint8_t dxl_error = 0;

  dxl_comm_result = packet_handler_->readTxRx(
    port_handler_, id_, address, length, data, &dxl_error);

  if (dxl_comm_result != COMM_SUCCESS) {
    error_print(packet_handler_->getTxRxResult(dxl_comm_result));
    return false;
  } else if (dxl_error != 0) {
    error_print(packet_handler_->getRxPacketError(dxl_error));
    return false;
  }

  return true;
}

uint8_t DynamixelSDKWrapper::read_byte(const uint16_t & address)
{
  uint8_t data[1]{};
  this->read(address, 1, &data[0]);

  return data[0];
}

bool DynamixelSDKWrapper::write(
  const uint16_t & address,
  const uint16_t & length,
  uint8_t * data)
{
  std::lock_guard<std::mutex> lock(sdk_handler_m_);

  int32_t dxl_comm_result = COMM_RX_FAIL;
  uint8_t dxl_error = 0;

  dxl_comm_result = packet_handler_->writeTxRx(
    port_handler_, id_, address, length, data, &dxl_error);

  if (dxl_comm_result != COMM_SUCCESS) {
    error_print(packet_handler_->getTxRxResult(dxl_comm_result));
    return false;
  } else if (dxl_error != 0) {
    error_print(packet_handler_->getRxPacketError(dxl_error));
    return false;
  }

  return true;
}

bool DynamixelSDKWrapper::write_byte(const uint16_t & address, uint8_t data)
{
  uint8_t * data_ptr = &data;
  return this->write(address, 1, &data_ptr[0]);
}
}  // namespace p3_capture_hardware
}  // namespace robotis
