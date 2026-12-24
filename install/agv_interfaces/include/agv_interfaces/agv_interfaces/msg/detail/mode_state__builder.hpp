// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from agv_interfaces:msg/ModeState.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/mode_state.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__MODE_STATE__BUILDER_HPP_
#define AGV_INTERFACES__MSG__DETAIL__MODE_STATE__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "agv_interfaces/msg/detail/mode_state__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace agv_interfaces
{

namespace msg
{

namespace builder
{

class Init_ModeState_authority_owner
{
public:
  explicit Init_ModeState_authority_owner(::agv_interfaces::msg::ModeState & msg)
  : msg_(msg)
  {}
  ::agv_interfaces::msg::ModeState authority_owner(::agv_interfaces::msg::ModeState::_authority_owner_type arg)
  {
    msg_.authority_owner = std::move(arg);
    return std::move(msg_);
  }

private:
  ::agv_interfaces::msg::ModeState msg_;
};

class Init_ModeState_dispatch_authority
{
public:
  explicit Init_ModeState_dispatch_authority(::agv_interfaces::msg::ModeState & msg)
  : msg_(msg)
  {}
  Init_ModeState_authority_owner dispatch_authority(::agv_interfaces::msg::ModeState::_dispatch_authority_type arg)
  {
    msg_.dispatch_authority = std::move(arg);
    return Init_ModeState_authority_owner(msg_);
  }

private:
  ::agv_interfaces::msg::ModeState msg_;
};

class Init_ModeState_blocking_errors
{
public:
  explicit Init_ModeState_blocking_errors(::agv_interfaces::msg::ModeState & msg)
  : msg_(msg)
  {}
  Init_ModeState_dispatch_authority blocking_errors(::agv_interfaces::msg::ModeState::_blocking_errors_type arg)
  {
    msg_.blocking_errors = std::move(arg);
    return Init_ModeState_dispatch_authority(msg_);
  }

private:
  ::agv_interfaces::msg::ModeState msg_;
};

class Init_ModeState_reason
{
public:
  explicit Init_ModeState_reason(::agv_interfaces::msg::ModeState & msg)
  : msg_(msg)
  {}
  Init_ModeState_blocking_errors reason(::agv_interfaces::msg::ModeState::_reason_type arg)
  {
    msg_.reason = std::move(arg);
    return Init_ModeState_blocking_errors(msg_);
  }

private:
  ::agv_interfaces::msg::ModeState msg_;
};

class Init_ModeState_transition_allowed
{
public:
  explicit Init_ModeState_transition_allowed(::agv_interfaces::msg::ModeState & msg)
  : msg_(msg)
  {}
  Init_ModeState_reason transition_allowed(::agv_interfaces::msg::ModeState::_transition_allowed_type arg)
  {
    msg_.transition_allowed = std::move(arg);
    return Init_ModeState_reason(msg_);
  }

private:
  ::agv_interfaces::msg::ModeState msg_;
};

class Init_ModeState_requested_mode
{
public:
  explicit Init_ModeState_requested_mode(::agv_interfaces::msg::ModeState & msg)
  : msg_(msg)
  {}
  Init_ModeState_transition_allowed requested_mode(::agv_interfaces::msg::ModeState::_requested_mode_type arg)
  {
    msg_.requested_mode = std::move(arg);
    return Init_ModeState_transition_allowed(msg_);
  }

private:
  ::agv_interfaces::msg::ModeState msg_;
};

class Init_ModeState_mode
{
public:
  explicit Init_ModeState_mode(::agv_interfaces::msg::ModeState & msg)
  : msg_(msg)
  {}
  Init_ModeState_requested_mode mode(::agv_interfaces::msg::ModeState::_mode_type arg)
  {
    msg_.mode = std::move(arg);
    return Init_ModeState_requested_mode(msg_);
  }

private:
  ::agv_interfaces::msg::ModeState msg_;
};

class Init_ModeState_header
{
public:
  Init_ModeState_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_ModeState_mode header(::agv_interfaces::msg::ModeState::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_ModeState_mode(msg_);
  }

private:
  ::agv_interfaces::msg::ModeState msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::agv_interfaces::msg::ModeState>()
{
  return agv_interfaces::msg::builder::Init_ModeState_header();
}

}  // namespace agv_interfaces

#endif  // AGV_INTERFACES__MSG__DETAIL__MODE_STATE__BUILDER_HPP_
