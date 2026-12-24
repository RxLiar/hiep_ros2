// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from agv_interfaces:msg/ErrorEvent.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/error_event.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__ERROR_EVENT__BUILDER_HPP_
#define AGV_INTERFACES__MSG__DETAIL__ERROR_EVENT__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "agv_interfaces/msg/detail/error_event__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace agv_interfaces
{

namespace msg
{

namespace builder
{

class Init_ErrorEvent_occurrences
{
public:
  explicit Init_ErrorEvent_occurrences(::agv_interfaces::msg::ErrorEvent & msg)
  : msg_(msg)
  {}
  ::agv_interfaces::msg::ErrorEvent occurrences(::agv_interfaces::msg::ErrorEvent::_occurrences_type arg)
  {
    msg_.occurrences = std::move(arg);
    return std::move(msg_);
  }

private:
  ::agv_interfaces::msg::ErrorEvent msg_;
};

class Init_ErrorEvent_config_hash
{
public:
  explicit Init_ErrorEvent_config_hash(::agv_interfaces::msg::ErrorEvent & msg)
  : msg_(msg)
  {}
  Init_ErrorEvent_occurrences config_hash(::agv_interfaces::msg::ErrorEvent::_config_hash_type arg)
  {
    msg_.config_hash = std::move(arg);
    return Init_ErrorEvent_occurrences(msg_);
  }

private:
  ::agv_interfaces::msg::ErrorEvent msg_;
};

class Init_ErrorEvent_trace_id
{
public:
  explicit Init_ErrorEvent_trace_id(::agv_interfaces::msg::ErrorEvent & msg)
  : msg_(msg)
  {}
  Init_ErrorEvent_config_hash trace_id(::agv_interfaces::msg::ErrorEvent::_trace_id_type arg)
  {
    msg_.trace_id = std::move(arg);
    return Init_ErrorEvent_config_hash(msg_);
  }

private:
  ::agv_interfaces::msg::ErrorEvent msg_;
};

class Init_ErrorEvent_detail
{
public:
  explicit Init_ErrorEvent_detail(::agv_interfaces::msg::ErrorEvent & msg)
  : msg_(msg)
  {}
  Init_ErrorEvent_trace_id detail(::agv_interfaces::msg::ErrorEvent::_detail_type arg)
  {
    msg_.detail = std::move(arg);
    return Init_ErrorEvent_trace_id(msg_);
  }

private:
  ::agv_interfaces::msg::ErrorEvent msg_;
};

class Init_ErrorEvent_source
{
public:
  explicit Init_ErrorEvent_source(::agv_interfaces::msg::ErrorEvent & msg)
  : msg_(msg)
  {}
  Init_ErrorEvent_detail source(::agv_interfaces::msg::ErrorEvent::_source_type arg)
  {
    msg_.source = std::move(arg);
    return Init_ErrorEvent_detail(msg_);
  }

private:
  ::agv_interfaces::msg::ErrorEvent msg_;
};

class Init_ErrorEvent_blocks
{
public:
  explicit Init_ErrorEvent_blocks(::agv_interfaces::msg::ErrorEvent & msg)
  : msg_(msg)
  {}
  Init_ErrorEvent_source blocks(::agv_interfaces::msg::ErrorEvent::_blocks_type arg)
  {
    msg_.blocks = std::move(arg);
    return Init_ErrorEvent_source(msg_);
  }

private:
  ::agv_interfaces::msg::ErrorEvent msg_;
};

class Init_ErrorEvent_state
{
public:
  explicit Init_ErrorEvent_state(::agv_interfaces::msg::ErrorEvent & msg)
  : msg_(msg)
  {}
  Init_ErrorEvent_blocks state(::agv_interfaces::msg::ErrorEvent::_state_type arg)
  {
    msg_.state = std::move(arg);
    return Init_ErrorEvent_blocks(msg_);
  }

private:
  ::agv_interfaces::msg::ErrorEvent msg_;
};

class Init_ErrorEvent_error_class
{
public:
  explicit Init_ErrorEvent_error_class(::agv_interfaces::msg::ErrorEvent & msg)
  : msg_(msg)
  {}
  Init_ErrorEvent_state error_class(::agv_interfaces::msg::ErrorEvent::_error_class_type arg)
  {
    msg_.error_class = std::move(arg);
    return Init_ErrorEvent_state(msg_);
  }

private:
  ::agv_interfaces::msg::ErrorEvent msg_;
};

class Init_ErrorEvent_code
{
public:
  explicit Init_ErrorEvent_code(::agv_interfaces::msg::ErrorEvent & msg)
  : msg_(msg)
  {}
  Init_ErrorEvent_error_class code(::agv_interfaces::msg::ErrorEvent::_code_type arg)
  {
    msg_.code = std::move(arg);
    return Init_ErrorEvent_error_class(msg_);
  }

private:
  ::agv_interfaces::msg::ErrorEvent msg_;
};

class Init_ErrorEvent_stamp
{
public:
  Init_ErrorEvent_stamp()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_ErrorEvent_code stamp(::agv_interfaces::msg::ErrorEvent::_stamp_type arg)
  {
    msg_.stamp = std::move(arg);
    return Init_ErrorEvent_code(msg_);
  }

private:
  ::agv_interfaces::msg::ErrorEvent msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::agv_interfaces::msg::ErrorEvent>()
{
  return agv_interfaces::msg::builder::Init_ErrorEvent_stamp();
}

}  // namespace agv_interfaces

#endif  // AGV_INTERFACES__MSG__DETAIL__ERROR_EVENT__BUILDER_HPP_
