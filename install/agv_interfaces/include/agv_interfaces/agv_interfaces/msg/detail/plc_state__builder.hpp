// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from agv_interfaces:msg/PlcState.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/plc_state.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__PLC_STATE__BUILDER_HPP_
#define AGV_INTERFACES__MSG__DETAIL__PLC_STATE__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "agv_interfaces/msg/detail/plc_state__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace agv_interfaces
{

namespace msg
{

namespace builder
{

class Init_PlcState_y_mask
{
public:
  explicit Init_PlcState_y_mask(::agv_interfaces::msg::PlcState & msg)
  : msg_(msg)
  {}
  ::agv_interfaces::msg::PlcState y_mask(::agv_interfaces::msg::PlcState::_y_mask_type arg)
  {
    msg_.y_mask = std::move(arg);
    return std::move(msg_);
  }

private:
  ::agv_interfaces::msg::PlcState msg_;
};

class Init_PlcState_x_mask
{
public:
  explicit Init_PlcState_x_mask(::agv_interfaces::msg::PlcState & msg)
  : msg_(msg)
  {}
  Init_PlcState_y_mask x_mask(::agv_interfaces::msg::PlcState::_x_mask_type arg)
  {
    msg_.x_mask = std::move(arg);
    return Init_PlcState_y_mask(msg_);
  }

private:
  ::agv_interfaces::msg::PlcState msg_;
};

class Init_PlcState_raw_valid
{
public:
  explicit Init_PlcState_raw_valid(::agv_interfaces::msg::PlcState & msg)
  : msg_(msg)
  {}
  Init_PlcState_x_mask raw_valid(::agv_interfaces::msg::PlcState::_raw_valid_type arg)
  {
    msg_.raw_valid = std::move(arg);
    return Init_PlcState_x_mask(msg_);
  }

private:
  ::agv_interfaces::msg::PlcState msg_;
};

class Init_PlcState_tower_light_mask
{
public:
  explicit Init_PlcState_tower_light_mask(::agv_interfaces::msg::PlcState & msg)
  : msg_(msg)
  {}
  Init_PlcState_raw_valid tower_light_mask(::agv_interfaces::msg::PlcState::_tower_light_mask_type arg)
  {
    msg_.tower_light_mask = std::move(arg);
    return Init_PlcState_raw_valid(msg_);
  }

private:
  ::agv_interfaces::msg::PlcState msg_;
};

class Init_PlcState_conveyor_mode
{
public:
  explicit Init_PlcState_conveyor_mode(::agv_interfaces::msg::PlcState & msg)
  : msg_(msg)
  {}
  Init_PlcState_tower_light_mask conveyor_mode(::agv_interfaces::msg::PlcState::_conveyor_mode_type arg)
  {
    msg_.conveyor_mode = std::move(arg);
    return Init_PlcState_tower_light_mask(msg_);
  }

private:
  ::agv_interfaces::msg::PlcState msg_;
};

class Init_PlcState_fault_mask
{
public:
  explicit Init_PlcState_fault_mask(::agv_interfaces::msg::PlcState & msg)
  : msg_(msg)
  {}
  Init_PlcState_conveyor_mode fault_mask(::agv_interfaces::msg::PlcState::_fault_mask_type arg)
  {
    msg_.fault_mask = std::move(arg);
    return Init_PlcState_conveyor_mode(msg_);
  }

private:
  ::agv_interfaces::msg::PlcState msg_;
};

class Init_PlcState_running_mask
{
public:
  explicit Init_PlcState_running_mask(::agv_interfaces::msg::PlcState & msg)
  : msg_(msg)
  {}
  Init_PlcState_fault_mask running_mask(::agv_interfaces::msg::PlcState::_running_mask_type arg)
  {
    msg_.running_mask = std::move(arg);
    return Init_PlcState_fault_mask(msg_);
  }

private:
  ::agv_interfaces::msg::PlcState msg_;
};

class Init_PlcState_cargo_mask
{
public:
  explicit Init_PlcState_cargo_mask(::agv_interfaces::msg::PlcState & msg)
  : msg_(msg)
  {}
  Init_PlcState_running_mask cargo_mask(::agv_interfaces::msg::PlcState::_cargo_mask_type arg)
  {
    msg_.cargo_mask = std::move(arg);
    return Init_PlcState_running_mask(msg_);
  }

private:
  ::agv_interfaces::msg::PlcState msg_;
};

class Init_PlcState_sensor_mask
{
public:
  explicit Init_PlcState_sensor_mask(::agv_interfaces::msg::PlcState & msg)
  : msg_(msg)
  {}
  Init_PlcState_cargo_mask sensor_mask(::agv_interfaces::msg::PlcState::_sensor_mask_type arg)
  {
    msg_.sensor_mask = std::move(arg);
    return Init_PlcState_cargo_mask(msg_);
  }

private:
  ::agv_interfaces::msg::PlcState msg_;
};

class Init_PlcState_horn
{
public:
  explicit Init_PlcState_horn(::agv_interfaces::msg::PlcState & msg)
  : msg_(msg)
  {}
  Init_PlcState_sensor_mask horn(::agv_interfaces::msg::PlcState::_horn_type arg)
  {
    msg_.horn = std::move(arg);
    return Init_PlcState_sensor_mask(msg_);
  }

private:
  ::agv_interfaces::msg::PlcState msg_;
};

class Init_PlcState_relay_fault
{
public:
  explicit Init_PlcState_relay_fault(::agv_interfaces::msg::PlcState & msg)
  : msg_(msg)
  {}
  Init_PlcState_horn relay_fault(::agv_interfaces::msg::PlcState::_relay_fault_type arg)
  {
    msg_.relay_fault = std::move(arg);
    return Init_PlcState_horn(msg_);
  }

private:
  ::agv_interfaces::msg::PlcState msg_;
};

class Init_PlcState_charge_contact
{
public:
  explicit Init_PlcState_charge_contact(::agv_interfaces::msg::PlcState & msg)
  : msg_(msg)
  {}
  Init_PlcState_relay_fault charge_contact(::agv_interfaces::msg::PlcState::_charge_contact_type arg)
  {
    msg_.charge_contact = std::move(arg);
    return Init_PlcState_relay_fault(msg_);
  }

private:
  ::agv_interfaces::msg::PlcState msg_;
};

class Init_PlcState_bumper_right
{
public:
  explicit Init_PlcState_bumper_right(::agv_interfaces::msg::PlcState & msg)
  : msg_(msg)
  {}
  Init_PlcState_charge_contact bumper_right(::agv_interfaces::msg::PlcState::_bumper_right_type arg)
  {
    msg_.bumper_right = std::move(arg);
    return Init_PlcState_charge_contact(msg_);
  }

private:
  ::agv_interfaces::msg::PlcState msg_;
};

class Init_PlcState_bumper_left
{
public:
  explicit Init_PlcState_bumper_left(::agv_interfaces::msg::PlcState & msg)
  : msg_(msg)
  {}
  Init_PlcState_bumper_right bumper_left(::agv_interfaces::msg::PlcState::_bumper_left_type arg)
  {
    msg_.bumper_left = std::move(arg);
    return Init_PlcState_bumper_right(msg_);
  }

private:
  ::agv_interfaces::msg::PlcState msg_;
};

class Init_PlcState_start_button
{
public:
  explicit Init_PlcState_start_button(::agv_interfaces::msg::PlcState & msg)
  : msg_(msg)
  {}
  Init_PlcState_bumper_left start_button(::agv_interfaces::msg::PlcState::_start_button_type arg)
  {
    msg_.start_button = std::move(arg);
    return Init_PlcState_bumper_left(msg_);
  }

private:
  ::agv_interfaces::msg::PlcState msg_;
};

class Init_PlcState_stop_button
{
public:
  explicit Init_PlcState_stop_button(::agv_interfaces::msg::PlcState & msg)
  : msg_(msg)
  {}
  Init_PlcState_start_button stop_button(::agv_interfaces::msg::PlcState::_stop_button_type arg)
  {
    msg_.stop_button = std::move(arg);
    return Init_PlcState_start_button(msg_);
  }

private:
  ::agv_interfaces::msg::PlcState msg_;
};

class Init_PlcState_estop
{
public:
  explicit Init_PlcState_estop(::agv_interfaces::msg::PlcState & msg)
  : msg_(msg)
  {}
  Init_PlcState_stop_button estop(::agv_interfaces::msg::PlcState::_estop_type arg)
  {
    msg_.estop = std::move(arg);
    return Init_PlcState_stop_button(msg_);
  }

private:
  ::agv_interfaces::msg::PlcState msg_;
};

class Init_PlcState_dropped_count
{
public:
  explicit Init_PlcState_dropped_count(::agv_interfaces::msg::PlcState & msg)
  : msg_(msg)
  {}
  Init_PlcState_estop dropped_count(::agv_interfaces::msg::PlcState::_dropped_count_type arg)
  {
    msg_.dropped_count = std::move(arg);
    return Init_PlcState_estop(msg_);
  }

private:
  ::agv_interfaces::msg::PlcState msg_;
};

class Init_PlcState_retry_count
{
public:
  explicit Init_PlcState_retry_count(::agv_interfaces::msg::PlcState & msg)
  : msg_(msg)
  {}
  Init_PlcState_dropped_count retry_count(::agv_interfaces::msg::PlcState::_retry_count_type arg)
  {
    msg_.retry_count = std::move(arg);
    return Init_PlcState_dropped_count(msg_);
  }

private:
  ::agv_interfaces::msg::PlcState msg_;
};

class Init_PlcState_nack_count
{
public:
  explicit Init_PlcState_nack_count(::agv_interfaces::msg::PlcState & msg)
  : msg_(msg)
  {}
  Init_PlcState_retry_count nack_count(::agv_interfaces::msg::PlcState::_nack_count_type arg)
  {
    msg_.nack_count = std::move(arg);
    return Init_PlcState_retry_count(msg_);
  }

private:
  ::agv_interfaces::msg::PlcState msg_;
};

class Init_PlcState_crc_errors_plc
{
public:
  explicit Init_PlcState_crc_errors_plc(::agv_interfaces::msg::PlcState & msg)
  : msg_(msg)
  {}
  Init_PlcState_nack_count crc_errors_plc(::agv_interfaces::msg::PlcState::_crc_errors_plc_type arg)
  {
    msg_.crc_errors_plc = std::move(arg);
    return Init_PlcState_nack_count(msg_);
  }

private:
  ::agv_interfaces::msg::PlcState msg_;
};

class Init_PlcState_crc_errors_host
{
public:
  explicit Init_PlcState_crc_errors_host(::agv_interfaces::msg::PlcState & msg)
  : msg_(msg)
  {}
  Init_PlcState_crc_errors_plc crc_errors_host(::agv_interfaces::msg::PlcState::_crc_errors_host_type arg)
  {
    msg_.crc_errors_host = std::move(arg);
    return Init_PlcState_crc_errors_plc(msg_);
  }

private:
  ::agv_interfaces::msg::PlcState msg_;
};

class Init_PlcState_tx_count
{
public:
  explicit Init_PlcState_tx_count(::agv_interfaces::msg::PlcState & msg)
  : msg_(msg)
  {}
  Init_PlcState_crc_errors_host tx_count(::agv_interfaces::msg::PlcState::_tx_count_type arg)
  {
    msg_.tx_count = std::move(arg);
    return Init_PlcState_crc_errors_host(msg_);
  }

private:
  ::agv_interfaces::msg::PlcState msg_;
};

class Init_PlcState_rx_count
{
public:
  explicit Init_PlcState_rx_count(::agv_interfaces::msg::PlcState & msg)
  : msg_(msg)
  {}
  Init_PlcState_tx_count rx_count(::agv_interfaces::msg::PlcState::_rx_count_type arg)
  {
    msg_.rx_count = std::move(arg);
    return Init_PlcState_tx_count(msg_);
  }

private:
  ::agv_interfaces::msg::PlcState msg_;
};

class Init_PlcState_rtt_ms
{
public:
  explicit Init_PlcState_rtt_ms(::agv_interfaces::msg::PlcState & msg)
  : msg_(msg)
  {}
  Init_PlcState_rx_count rtt_ms(::agv_interfaces::msg::PlcState::_rtt_ms_type arg)
  {
    msg_.rtt_ms = std::move(arg);
    return Init_PlcState_rx_count(msg_);
  }

private:
  ::agv_interfaces::msg::PlcState msg_;
};

class Init_PlcState_age_s
{
public:
  explicit Init_PlcState_age_s(::agv_interfaces::msg::PlcState & msg)
  : msg_(msg)
  {}
  Init_PlcState_rtt_ms age_s(::agv_interfaces::msg::PlcState::_age_s_type arg)
  {
    msg_.age_s = std::move(arg);
    return Init_PlcState_rtt_ms(msg_);
  }

private:
  ::agv_interfaces::msg::PlcState msg_;
};

class Init_PlcState_uptime_ms
{
public:
  explicit Init_PlcState_uptime_ms(::agv_interfaces::msg::PlcState & msg)
  : msg_(msg)
  {}
  Init_PlcState_age_s uptime_ms(::agv_interfaces::msg::PlcState::_uptime_ms_type arg)
  {
    msg_.uptime_ms = std::move(arg);
    return Init_PlcState_age_s(msg_);
  }

private:
  ::agv_interfaces::msg::PlcState msg_;
};

class Init_PlcState_firmware
{
public:
  explicit Init_PlcState_firmware(::agv_interfaces::msg::PlcState & msg)
  : msg_(msg)
  {}
  Init_PlcState_uptime_ms firmware(::agv_interfaces::msg::PlcState::_firmware_type arg)
  {
    msg_.firmware = std::move(arg);
    return Init_PlcState_uptime_ms(msg_);
  }

private:
  ::agv_interfaces::msg::PlcState msg_;
};

class Init_PlcState_port
{
public:
  explicit Init_PlcState_port(::agv_interfaces::msg::PlcState & msg)
  : msg_(msg)
  {}
  Init_PlcState_firmware port(::agv_interfaces::msg::PlcState::_port_type arg)
  {
    msg_.port = std::move(arg);
    return Init_PlcState_firmware(msg_);
  }

private:
  ::agv_interfaces::msg::PlcState msg_;
};

class Init_PlcState_online
{
public:
  explicit Init_PlcState_online(::agv_interfaces::msg::PlcState & msg)
  : msg_(msg)
  {}
  Init_PlcState_port online(::agv_interfaces::msg::PlcState::_online_type arg)
  {
    msg_.online = std::move(arg);
    return Init_PlcState_port(msg_);
  }

private:
  ::agv_interfaces::msg::PlcState msg_;
};

class Init_PlcState_header
{
public:
  Init_PlcState_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_PlcState_online header(::agv_interfaces::msg::PlcState::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_PlcState_online(msg_);
  }

private:
  ::agv_interfaces::msg::PlcState msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::agv_interfaces::msg::PlcState>()
{
  return agv_interfaces::msg::builder::Init_PlcState_header();
}

}  // namespace agv_interfaces

#endif  // AGV_INTERFACES__MSG__DETAIL__PLC_STATE__BUILDER_HPP_
