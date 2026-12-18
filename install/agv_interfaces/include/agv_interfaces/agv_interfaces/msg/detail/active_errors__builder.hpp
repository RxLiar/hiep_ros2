// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from agv_interfaces:msg/ActiveErrors.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/active_errors.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__ACTIVE_ERRORS__BUILDER_HPP_
#define AGV_INTERFACES__MSG__DETAIL__ACTIVE_ERRORS__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "agv_interfaces/msg/detail/active_errors__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace agv_interfaces
{

namespace msg
{

namespace builder
{

class Init_ActiveErrors_errors
{
public:
  explicit Init_ActiveErrors_errors(::agv_interfaces::msg::ActiveErrors & msg)
  : msg_(msg)
  {}
  ::agv_interfaces::msg::ActiveErrors errors(::agv_interfaces::msg::ActiveErrors::_errors_type arg)
  {
    msg_.errors = std::move(arg);
    return std::move(msg_);
  }

private:
  ::agv_interfaces::msg::ActiveErrors msg_;
};

class Init_ActiveErrors_header
{
public:
  Init_ActiveErrors_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_ActiveErrors_errors header(::agv_interfaces::msg::ActiveErrors::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_ActiveErrors_errors(msg_);
  }

private:
  ::agv_interfaces::msg::ActiveErrors msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::agv_interfaces::msg::ActiveErrors>()
{
  return agv_interfaces::msg::builder::Init_ActiveErrors_header();
}

}  // namespace agv_interfaces

#endif  // AGV_INTERFACES__MSG__DETAIL__ACTIVE_ERRORS__BUILDER_HPP_
