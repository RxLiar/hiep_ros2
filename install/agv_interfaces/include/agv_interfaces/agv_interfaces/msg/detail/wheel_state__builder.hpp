// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from agv_interfaces:msg/WheelState.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/wheel_state.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__WHEEL_STATE__BUILDER_HPP_
#define AGV_INTERFACES__MSG__DETAIL__WHEEL_STATE__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "agv_interfaces/msg/detail/wheel_state__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace agv_interfaces
{

namespace msg
{

namespace builder
{

class Init_WheelState_enabled
{
public:
  explicit Init_WheelState_enabled(::agv_interfaces::msg::WheelState & msg)
  : msg_(msg)
  {}
  ::agv_interfaces::msg::WheelState enabled(::agv_interfaces::msg::WheelState::_enabled_type arg)
  {
    msg_.enabled = std::move(arg);
    return std::move(msg_);
  }

private:
  ::agv_interfaces::msg::WheelState msg_;
};

class Init_WheelState_right_fault_code
{
public:
  explicit Init_WheelState_right_fault_code(::agv_interfaces::msg::WheelState & msg)
  : msg_(msg)
  {}
  Init_WheelState_enabled right_fault_code(::agv_interfaces::msg::WheelState::_right_fault_code_type arg)
  {
    msg_.right_fault_code = std::move(arg);
    return Init_WheelState_enabled(msg_);
  }

private:
  ::agv_interfaces::msg::WheelState msg_;
};

class Init_WheelState_left_fault_code
{
public:
  explicit Init_WheelState_left_fault_code(::agv_interfaces::msg::WheelState & msg)
  : msg_(msg)
  {}
  Init_WheelState_right_fault_code left_fault_code(::agv_interfaces::msg::WheelState::_left_fault_code_type arg)
  {
    msg_.left_fault_code = std::move(arg);
    return Init_WheelState_right_fault_code(msg_);
  }

private:
  ::agv_interfaces::msg::WheelState msg_;
};

class Init_WheelState_right_temperature_c
{
public:
  explicit Init_WheelState_right_temperature_c(::agv_interfaces::msg::WheelState & msg)
  : msg_(msg)
  {}
  Init_WheelState_left_fault_code right_temperature_c(::agv_interfaces::msg::WheelState::_right_temperature_c_type arg)
  {
    msg_.right_temperature_c = std::move(arg);
    return Init_WheelState_left_fault_code(msg_);
  }

private:
  ::agv_interfaces::msg::WheelState msg_;
};

class Init_WheelState_left_temperature_c
{
public:
  explicit Init_WheelState_left_temperature_c(::agv_interfaces::msg::WheelState & msg)
  : msg_(msg)
  {}
  Init_WheelState_right_temperature_c left_temperature_c(::agv_interfaces::msg::WheelState::_left_temperature_c_type arg)
  {
    msg_.left_temperature_c = std::move(arg);
    return Init_WheelState_right_temperature_c(msg_);
  }

private:
  ::agv_interfaces::msg::WheelState msg_;
};

class Init_WheelState_right_current_a
{
public:
  explicit Init_WheelState_right_current_a(::agv_interfaces::msg::WheelState & msg)
  : msg_(msg)
  {}
  Init_WheelState_left_temperature_c right_current_a(::agv_interfaces::msg::WheelState::_right_current_a_type arg)
  {
    msg_.right_current_a = std::move(arg);
    return Init_WheelState_left_temperature_c(msg_);
  }

private:
  ::agv_interfaces::msg::WheelState msg_;
};

class Init_WheelState_left_current_a
{
public:
  explicit Init_WheelState_left_current_a(::agv_interfaces::msg::WheelState & msg)
  : msg_(msg)
  {}
  Init_WheelState_right_current_a left_current_a(::agv_interfaces::msg::WheelState::_left_current_a_type arg)
  {
    msg_.left_current_a = std::move(arg);
    return Init_WheelState_right_current_a(msg_);
  }

private:
  ::agv_interfaces::msg::WheelState msg_;
};

class Init_WheelState_right_velocity_rad_s
{
public:
  explicit Init_WheelState_right_velocity_rad_s(::agv_interfaces::msg::WheelState & msg)
  : msg_(msg)
  {}
  Init_WheelState_left_current_a right_velocity_rad_s(::agv_interfaces::msg::WheelState::_right_velocity_rad_s_type arg)
  {
    msg_.right_velocity_rad_s = std::move(arg);
    return Init_WheelState_left_current_a(msg_);
  }

private:
  ::agv_interfaces::msg::WheelState msg_;
};

class Init_WheelState_left_velocity_rad_s
{
public:
  explicit Init_WheelState_left_velocity_rad_s(::agv_interfaces::msg::WheelState & msg)
  : msg_(msg)
  {}
  Init_WheelState_right_velocity_rad_s left_velocity_rad_s(::agv_interfaces::msg::WheelState::_left_velocity_rad_s_type arg)
  {
    msg_.left_velocity_rad_s = std::move(arg);
    return Init_WheelState_right_velocity_rad_s(msg_);
  }

private:
  ::agv_interfaces::msg::WheelState msg_;
};

class Init_WheelState_right_position_rad
{
public:
  explicit Init_WheelState_right_position_rad(::agv_interfaces::msg::WheelState & msg)
  : msg_(msg)
  {}
  Init_WheelState_left_velocity_rad_s right_position_rad(::agv_interfaces::msg::WheelState::_right_position_rad_type arg)
  {
    msg_.right_position_rad = std::move(arg);
    return Init_WheelState_left_velocity_rad_s(msg_);
  }

private:
  ::agv_interfaces::msg::WheelState msg_;
};

class Init_WheelState_left_position_rad
{
public:
  explicit Init_WheelState_left_position_rad(::agv_interfaces::msg::WheelState & msg)
  : msg_(msg)
  {}
  Init_WheelState_right_position_rad left_position_rad(::agv_interfaces::msg::WheelState::_left_position_rad_type arg)
  {
    msg_.left_position_rad = std::move(arg);
    return Init_WheelState_right_position_rad(msg_);
  }

private:
  ::agv_interfaces::msg::WheelState msg_;
};

class Init_WheelState_header
{
public:
  Init_WheelState_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_WheelState_left_position_rad header(::agv_interfaces::msg::WheelState::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_WheelState_left_position_rad(msg_);
  }

private:
  ::agv_interfaces::msg::WheelState msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::agv_interfaces::msg::WheelState>()
{
  return agv_interfaces::msg::builder::Init_WheelState_header();
}

}  // namespace agv_interfaces

#endif  // AGV_INTERFACES__MSG__DETAIL__WHEEL_STATE__BUILDER_HPP_
