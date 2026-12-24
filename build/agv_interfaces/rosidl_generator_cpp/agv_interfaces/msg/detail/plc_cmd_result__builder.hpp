// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from agv_interfaces:msg/PlcCmdResult.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/plc_cmd_result.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__PLC_CMD_RESULT__BUILDER_HPP_
#define AGV_INTERFACES__MSG__DETAIL__PLC_CMD_RESULT__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "agv_interfaces/msg/detail/plc_cmd_result__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace agv_interfaces
{

namespace msg
{

namespace builder
{

class Init_PlcCmdResult_latency_ms
{
public:
  explicit Init_PlcCmdResult_latency_ms(::agv_interfaces::msg::PlcCmdResult & msg)
  : msg_(msg)
  {}
  ::agv_interfaces::msg::PlcCmdResult latency_ms(::agv_interfaces::msg::PlcCmdResult::_latency_ms_type arg)
  {
    msg_.latency_ms = std::move(arg);
    return std::move(msg_);
  }

private:
  ::agv_interfaces::msg::PlcCmdResult msg_;
};

class Init_PlcCmdResult_reason
{
public:
  explicit Init_PlcCmdResult_reason(::agv_interfaces::msg::PlcCmdResult & msg)
  : msg_(msg)
  {}
  Init_PlcCmdResult_latency_ms reason(::agv_interfaces::msg::PlcCmdResult::_reason_type arg)
  {
    msg_.reason = std::move(arg);
    return Init_PlcCmdResult_latency_ms(msg_);
  }

private:
  ::agv_interfaces::msg::PlcCmdResult msg_;
};

class Init_PlcCmdResult_ok
{
public:
  explicit Init_PlcCmdResult_ok(::agv_interfaces::msg::PlcCmdResult & msg)
  : msg_(msg)
  {}
  Init_PlcCmdResult_reason ok(::agv_interfaces::msg::PlcCmdResult::_ok_type arg)
  {
    msg_.ok = std::move(arg);
    return Init_PlcCmdResult_reason(msg_);
  }

private:
  ::agv_interfaces::msg::PlcCmdResult msg_;
};

class Init_PlcCmdResult_description
{
public:
  explicit Init_PlcCmdResult_description(::agv_interfaces::msg::PlcCmdResult & msg)
  : msg_(msg)
  {}
  Init_PlcCmdResult_ok description(::agv_interfaces::msg::PlcCmdResult::_description_type arg)
  {
    msg_.description = std::move(arg);
    return Init_PlcCmdResult_ok(msg_);
  }

private:
  ::agv_interfaces::msg::PlcCmdResult msg_;
};

class Init_PlcCmdResult_command
{
public:
  explicit Init_PlcCmdResult_command(::agv_interfaces::msg::PlcCmdResult & msg)
  : msg_(msg)
  {}
  Init_PlcCmdResult_description command(::agv_interfaces::msg::PlcCmdResult::_command_type arg)
  {
    msg_.command = std::move(arg);
    return Init_PlcCmdResult_description(msg_);
  }

private:
  ::agv_interfaces::msg::PlcCmdResult msg_;
};

class Init_PlcCmdResult_stamp
{
public:
  Init_PlcCmdResult_stamp()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_PlcCmdResult_command stamp(::agv_interfaces::msg::PlcCmdResult::_stamp_type arg)
  {
    msg_.stamp = std::move(arg);
    return Init_PlcCmdResult_command(msg_);
  }

private:
  ::agv_interfaces::msg::PlcCmdResult msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::agv_interfaces::msg::PlcCmdResult>()
{
  return agv_interfaces::msg::builder::Init_PlcCmdResult_stamp();
}

}  // namespace agv_interfaces

#endif  // AGV_INTERFACES__MSG__DETAIL__PLC_CMD_RESULT__BUILDER_HPP_
