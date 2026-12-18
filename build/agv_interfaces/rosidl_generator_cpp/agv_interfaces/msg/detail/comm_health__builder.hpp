// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from agv_interfaces:msg/CommHealth.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/comm_health.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__COMM_HEALTH__BUILDER_HPP_
#define AGV_INTERFACES__MSG__DETAIL__COMM_HEALTH__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "agv_interfaces/msg/detail/comm_health__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace agv_interfaces
{

namespace msg
{

namespace builder
{

class Init_CommHealth_links
{
public:
  explicit Init_CommHealth_links(::agv_interfaces::msg::CommHealth & msg)
  : msg_(msg)
  {}
  ::agv_interfaces::msg::CommHealth links(::agv_interfaces::msg::CommHealth::_links_type arg)
  {
    msg_.links = std::move(arg);
    return std::move(msg_);
  }

private:
  ::agv_interfaces::msg::CommHealth msg_;
};

class Init_CommHealth_header
{
public:
  Init_CommHealth_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_CommHealth_links header(::agv_interfaces::msg::CommHealth::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_CommHealth_links(msg_);
  }

private:
  ::agv_interfaces::msg::CommHealth msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::agv_interfaces::msg::CommHealth>()
{
  return agv_interfaces::msg::builder::Init_CommHealth_header();
}

}  // namespace agv_interfaces

#endif  // AGV_INTERFACES__MSG__DETAIL__COMM_HEALTH__BUILDER_HPP_
