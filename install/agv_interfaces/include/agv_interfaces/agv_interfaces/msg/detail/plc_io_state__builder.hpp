// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from agv_interfaces:msg/PlcIoState.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/plc_io_state.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__PLC_IO_STATE__BUILDER_HPP_
#define AGV_INTERFACES__MSG__DETAIL__PLC_IO_STATE__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "agv_interfaces/msg/detail/plc_io_state__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace agv_interfaces
{

namespace msg
{

namespace builder
{

class Init_PlcIoState_pio_out_mask
{
public:
  explicit Init_PlcIoState_pio_out_mask(::agv_interfaces::msg::PlcIoState & msg)
  : msg_(msg)
  {}
  ::agv_interfaces::msg::PlcIoState pio_out_mask(::agv_interfaces::msg::PlcIoState::_pio_out_mask_type arg)
  {
    msg_.pio_out_mask = std::move(arg);
    return std::move(msg_);
  }

private:
  ::agv_interfaces::msg::PlcIoState msg_;
};

class Init_PlcIoState_pio_in_mask
{
public:
  explicit Init_PlcIoState_pio_in_mask(::agv_interfaces::msg::PlcIoState & msg)
  : msg_(msg)
  {}
  Init_PlcIoState_pio_out_mask pio_in_mask(::agv_interfaces::msg::PlcIoState::_pio_in_mask_type arg)
  {
    msg_.pio_in_mask = std::move(arg);
    return Init_PlcIoState_pio_out_mask(msg_);
  }

private:
  ::agv_interfaces::msg::PlcIoState msg_;
};

class Init_PlcIoState_sensor_mask
{
public:
  explicit Init_PlcIoState_sensor_mask(::agv_interfaces::msg::PlcIoState & msg)
  : msg_(msg)
  {}
  Init_PlcIoState_pio_in_mask sensor_mask(::agv_interfaces::msg::PlcIoState::_sensor_mask_type arg)
  {
    msg_.sensor_mask = std::move(arg);
    return Init_PlcIoState_pio_in_mask(msg_);
  }

private:
  ::agv_interfaces::msg::PlcIoState msg_;
};

class Init_PlcIoState_tower_light_mask
{
public:
  explicit Init_PlcIoState_tower_light_mask(::agv_interfaces::msg::PlcIoState & msg)
  : msg_(msg)
  {}
  Init_PlcIoState_sensor_mask tower_light_mask(::agv_interfaces::msg::PlcIoState::_tower_light_mask_type arg)
  {
    msg_.tower_light_mask = std::move(arg);
    return Init_PlcIoState_sensor_mask(msg_);
  }

private:
  ::agv_interfaces::msg::PlcIoState msg_;
};

class Init_PlcIoState_cargo_present
{
public:
  explicit Init_PlcIoState_cargo_present(::agv_interfaces::msg::PlcIoState & msg)
  : msg_(msg)
  {}
  Init_PlcIoState_tower_light_mask cargo_present(::agv_interfaces::msg::PlcIoState::_cargo_present_type arg)
  {
    msg_.cargo_present = std::move(arg);
    return Init_PlcIoState_tower_light_mask(msg_);
  }

private:
  ::agv_interfaces::msg::PlcIoState msg_;
};

class Init_PlcIoState_bumper_right
{
public:
  explicit Init_PlcIoState_bumper_right(::agv_interfaces::msg::PlcIoState & msg)
  : msg_(msg)
  {}
  Init_PlcIoState_cargo_present bumper_right(::agv_interfaces::msg::PlcIoState::_bumper_right_type arg)
  {
    msg_.bumper_right = std::move(arg);
    return Init_PlcIoState_cargo_present(msg_);
  }

private:
  ::agv_interfaces::msg::PlcIoState msg_;
};

class Init_PlcIoState_bumper_left
{
public:
  explicit Init_PlcIoState_bumper_left(::agv_interfaces::msg::PlcIoState & msg)
  : msg_(msg)
  {}
  Init_PlcIoState_bumper_right bumper_left(::agv_interfaces::msg::PlcIoState::_bumper_left_type arg)
  {
    msg_.bumper_left = std::move(arg);
    return Init_PlcIoState_bumper_right(msg_);
  }

private:
  ::agv_interfaces::msg::PlcIoState msg_;
};

class Init_PlcIoState_stop_button
{
public:
  explicit Init_PlcIoState_stop_button(::agv_interfaces::msg::PlcIoState & msg)
  : msg_(msg)
  {}
  Init_PlcIoState_bumper_left stop_button(::agv_interfaces::msg::PlcIoState::_stop_button_type arg)
  {
    msg_.stop_button = std::move(arg);
    return Init_PlcIoState_bumper_left(msg_);
  }

private:
  ::agv_interfaces::msg::PlcIoState msg_;
};

class Init_PlcIoState_start_button
{
public:
  explicit Init_PlcIoState_start_button(::agv_interfaces::msg::PlcIoState & msg)
  : msg_(msg)
  {}
  Init_PlcIoState_stop_button start_button(::agv_interfaces::msg::PlcIoState::_start_button_type arg)
  {
    msg_.start_button = std::move(arg);
    return Init_PlcIoState_stop_button(msg_);
  }

private:
  ::agv_interfaces::msg::PlcIoState msg_;
};

class Init_PlcIoState_estop_hw
{
public:
  explicit Init_PlcIoState_estop_hw(::agv_interfaces::msg::PlcIoState & msg)
  : msg_(msg)
  {}
  Init_PlcIoState_start_button estop_hw(::agv_interfaces::msg::PlcIoState::_estop_hw_type arg)
  {
    msg_.estop_hw = std::move(arg);
    return Init_PlcIoState_start_button(msg_);
  }

private:
  ::agv_interfaces::msg::PlcIoState msg_;
};

class Init_PlcIoState_online
{
public:
  explicit Init_PlcIoState_online(::agv_interfaces::msg::PlcIoState & msg)
  : msg_(msg)
  {}
  Init_PlcIoState_estop_hw online(::agv_interfaces::msg::PlcIoState::_online_type arg)
  {
    msg_.online = std::move(arg);
    return Init_PlcIoState_estop_hw(msg_);
  }

private:
  ::agv_interfaces::msg::PlcIoState msg_;
};

class Init_PlcIoState_header
{
public:
  Init_PlcIoState_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_PlcIoState_online header(::agv_interfaces::msg::PlcIoState::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_PlcIoState_online(msg_);
  }

private:
  ::agv_interfaces::msg::PlcIoState msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::agv_interfaces::msg::PlcIoState>()
{
  return agv_interfaces::msg::builder::Init_PlcIoState_header();
}

}  // namespace agv_interfaces

#endif  // AGV_INTERFACES__MSG__DETAIL__PLC_IO_STATE__BUILDER_HPP_
