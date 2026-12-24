// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from agv_interfaces:msg/CommLink.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/comm_link.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__COMM_LINK__BUILDER_HPP_
#define AGV_INTERFACES__MSG__DETAIL__COMM_LINK__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "agv_interfaces/msg/detail/comm_link__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace agv_interfaces
{

namespace msg
{

namespace builder
{

class Init_CommLink_detail
{
public:
  explicit Init_CommLink_detail(::agv_interfaces::msg::CommLink & msg)
  : msg_(msg)
  {}
  ::agv_interfaces::msg::CommLink detail(::agv_interfaces::msg::CommLink::_detail_type arg)
  {
    msg_.detail = std::move(arg);
    return std::move(msg_);
  }

private:
  ::agv_interfaces::msg::CommLink msg_;
};

class Init_CommLink_last_error_code
{
public:
  explicit Init_CommLink_last_error_code(::agv_interfaces::msg::CommLink & msg)
  : msg_(msg)
  {}
  Init_CommLink_detail last_error_code(::agv_interfaces::msg::CommLink::_last_error_code_type arg)
  {
    msg_.last_error_code = std::move(arg);
    return Init_CommLink_detail(msg_);
  }

private:
  ::agv_interfaces::msg::CommLink msg_;
};

class Init_CommLink_latency_ms
{
public:
  explicit Init_CommLink_latency_ms(::agv_interfaces::msg::CommLink & msg)
  : msg_(msg)
  {}
  Init_CommLink_last_error_code latency_ms(::agv_interfaces::msg::CommLink::_latency_ms_type arg)
  {
    msg_.latency_ms = std::move(arg);
    return Init_CommLink_last_error_code(msg_);
  }

private:
  ::agv_interfaces::msg::CommLink msg_;
};

class Init_CommLink_error_count
{
public:
  explicit Init_CommLink_error_count(::agv_interfaces::msg::CommLink & msg)
  : msg_(msg)
  {}
  Init_CommLink_latency_ms error_count(::agv_interfaces::msg::CommLink::_error_count_type arg)
  {
    msg_.error_count = std::move(arg);
    return Init_CommLink_latency_ms(msg_);
  }

private:
  ::agv_interfaces::msg::CommLink msg_;
};

class Init_CommLink_tx_count
{
public:
  explicit Init_CommLink_tx_count(::agv_interfaces::msg::CommLink & msg)
  : msg_(msg)
  {}
  Init_CommLink_error_count tx_count(::agv_interfaces::msg::CommLink::_tx_count_type arg)
  {
    msg_.tx_count = std::move(arg);
    return Init_CommLink_error_count(msg_);
  }

private:
  ::agv_interfaces::msg::CommLink msg_;
};

class Init_CommLink_rx_count
{
public:
  explicit Init_CommLink_rx_count(::agv_interfaces::msg::CommLink & msg)
  : msg_(msg)
  {}
  Init_CommLink_tx_count rx_count(::agv_interfaces::msg::CommLink::_rx_count_type arg)
  {
    msg_.rx_count = std::move(arg);
    return Init_CommLink_tx_count(msg_);
  }

private:
  ::agv_interfaces::msg::CommLink msg_;
};

class Init_CommLink_last_rx_age_s
{
public:
  explicit Init_CommLink_last_rx_age_s(::agv_interfaces::msg::CommLink & msg)
  : msg_(msg)
  {}
  Init_CommLink_rx_count last_rx_age_s(::agv_interfaces::msg::CommLink::_last_rx_age_s_type arg)
  {
    msg_.last_rx_age_s = std::move(arg);
    return Init_CommLink_rx_count(msg_);
  }

private:
  ::agv_interfaces::msg::CommLink msg_;
};

class Init_CommLink_state
{
public:
  explicit Init_CommLink_state(::agv_interfaces::msg::CommLink & msg)
  : msg_(msg)
  {}
  Init_CommLink_last_rx_age_s state(::agv_interfaces::msg::CommLink::_state_type arg)
  {
    msg_.state = std::move(arg);
    return Init_CommLink_last_rx_age_s(msg_);
  }

private:
  ::agv_interfaces::msg::CommLink msg_;
};

class Init_CommLink_protocol
{
public:
  explicit Init_CommLink_protocol(::agv_interfaces::msg::CommLink & msg)
  : msg_(msg)
  {}
  Init_CommLink_state protocol(::agv_interfaces::msg::CommLink::_protocol_type arg)
  {
    msg_.protocol = std::move(arg);
    return Init_CommLink_state(msg_);
  }

private:
  ::agv_interfaces::msg::CommLink msg_;
};

class Init_CommLink_name
{
public:
  Init_CommLink_name()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_CommLink_protocol name(::agv_interfaces::msg::CommLink::_name_type arg)
  {
    msg_.name = std::move(arg);
    return Init_CommLink_protocol(msg_);
  }

private:
  ::agv_interfaces::msg::CommLink msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::agv_interfaces::msg::CommLink>()
{
  return agv_interfaces::msg::builder::Init_CommLink_name();
}

}  // namespace agv_interfaces

#endif  // AGV_INTERFACES__MSG__DETAIL__COMM_LINK__BUILDER_HPP_
