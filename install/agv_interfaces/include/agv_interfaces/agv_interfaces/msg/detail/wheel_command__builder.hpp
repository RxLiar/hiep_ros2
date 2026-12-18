// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from agv_interfaces:msg/WheelCommand.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/wheel_command.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__WHEEL_COMMAND__BUILDER_HPP_
#define AGV_INTERFACES__MSG__DETAIL__WHEEL_COMMAND__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "agv_interfaces/msg/detail/wheel_command__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace agv_interfaces
{

namespace msg
{

namespace builder
{

class Init_WheelCommand_enable
{
public:
  explicit Init_WheelCommand_enable(::agv_interfaces::msg::WheelCommand & msg)
  : msg_(msg)
  {}
  ::agv_interfaces::msg::WheelCommand enable(::agv_interfaces::msg::WheelCommand::_enable_type arg)
  {
    msg_.enable = std::move(arg);
    return std::move(msg_);
  }

private:
  ::agv_interfaces::msg::WheelCommand msg_;
};

class Init_WheelCommand_right_rad_s
{
public:
  explicit Init_WheelCommand_right_rad_s(::agv_interfaces::msg::WheelCommand & msg)
  : msg_(msg)
  {}
  Init_WheelCommand_enable right_rad_s(::agv_interfaces::msg::WheelCommand::_right_rad_s_type arg)
  {
    msg_.right_rad_s = std::move(arg);
    return Init_WheelCommand_enable(msg_);
  }

private:
  ::agv_interfaces::msg::WheelCommand msg_;
};

class Init_WheelCommand_left_rad_s
{
public:
  explicit Init_WheelCommand_left_rad_s(::agv_interfaces::msg::WheelCommand & msg)
  : msg_(msg)
  {}
  Init_WheelCommand_right_rad_s left_rad_s(::agv_interfaces::msg::WheelCommand::_left_rad_s_type arg)
  {
    msg_.left_rad_s = std::move(arg);
    return Init_WheelCommand_right_rad_s(msg_);
  }

private:
  ::agv_interfaces::msg::WheelCommand msg_;
};

class Init_WheelCommand_header
{
public:
  Init_WheelCommand_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_WheelCommand_left_rad_s header(::agv_interfaces::msg::WheelCommand::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_WheelCommand_left_rad_s(msg_);
  }

private:
  ::agv_interfaces::msg::WheelCommand msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::agv_interfaces::msg::WheelCommand>()
{
  return agv_interfaces::msg::builder::Init_WheelCommand_header();
}

}  // namespace agv_interfaces

#endif  // AGV_INTERFACES__MSG__DETAIL__WHEEL_COMMAND__BUILDER_HPP_
