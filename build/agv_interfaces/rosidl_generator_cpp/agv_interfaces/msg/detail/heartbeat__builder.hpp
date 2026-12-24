// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from agv_interfaces:msg/Heartbeat.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/heartbeat.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__HEARTBEAT__BUILDER_HPP_
#define AGV_INTERFACES__MSG__DETAIL__HEARTBEAT__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "agv_interfaces/msg/detail/heartbeat__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace agv_interfaces
{

namespace msg
{

namespace builder
{

class Init_Heartbeat_detail
{
public:
  explicit Init_Heartbeat_detail(::agv_interfaces::msg::Heartbeat & msg)
  : msg_(msg)
  {}
  ::agv_interfaces::msg::Heartbeat detail(::agv_interfaces::msg::Heartbeat::_detail_type arg)
  {
    msg_.detail = std::move(arg);
    return std::move(msg_);
  }

private:
  ::agv_interfaces::msg::Heartbeat msg_;
};

class Init_Heartbeat_state
{
public:
  explicit Init_Heartbeat_state(::agv_interfaces::msg::Heartbeat & msg)
  : msg_(msg)
  {}
  Init_Heartbeat_detail state(::agv_interfaces::msg::Heartbeat::_state_type arg)
  {
    msg_.state = std::move(arg);
    return Init_Heartbeat_detail(msg_);
  }

private:
  ::agv_interfaces::msg::Heartbeat msg_;
};

class Init_Heartbeat_node
{
public:
  explicit Init_Heartbeat_node(::agv_interfaces::msg::Heartbeat & msg)
  : msg_(msg)
  {}
  Init_Heartbeat_state node(::agv_interfaces::msg::Heartbeat::_node_type arg)
  {
    msg_.node = std::move(arg);
    return Init_Heartbeat_state(msg_);
  }

private:
  ::agv_interfaces::msg::Heartbeat msg_;
};

class Init_Heartbeat_header
{
public:
  Init_Heartbeat_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_Heartbeat_node header(::agv_interfaces::msg::Heartbeat::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_Heartbeat_node(msg_);
  }

private:
  ::agv_interfaces::msg::Heartbeat msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::agv_interfaces::msg::Heartbeat>()
{
  return agv_interfaces::msg::builder::Init_Heartbeat_header();
}

}  // namespace agv_interfaces

#endif  // AGV_INTERFACES__MSG__DETAIL__HEARTBEAT__BUILDER_HPP_
