// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from agv_interfaces:msg/MissionState.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/mission_state.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__MISSION_STATE__BUILDER_HPP_
#define AGV_INTERFACES__MSG__DETAIL__MISSION_STATE__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "agv_interfaces/msg/detail/mission_state__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace agv_interfaces
{

namespace msg
{

namespace builder
{

class Init_MissionState_detail
{
public:
  explicit Init_MissionState_detail(::agv_interfaces::msg::MissionState & msg)
  : msg_(msg)
  {}
  ::agv_interfaces::msg::MissionState detail(::agv_interfaces::msg::MissionState::_detail_type arg)
  {
    msg_.detail = std::move(arg);
    return std::move(msg_);
  }

private:
  ::agv_interfaces::msg::MissionState msg_;
};

class Init_MissionState_error_code
{
public:
  explicit Init_MissionState_error_code(::agv_interfaces::msg::MissionState & msg)
  : msg_(msg)
  {}
  Init_MissionState_detail error_code(::agv_interfaces::msg::MissionState::_error_code_type arg)
  {
    msg_.error_code = std::move(arg);
    return Init_MissionState_detail(msg_);
  }

private:
  ::agv_interfaces::msg::MissionState msg_;
};

class Init_MissionState_progress_pct
{
public:
  explicit Init_MissionState_progress_pct(::agv_interfaces::msg::MissionState & msg)
  : msg_(msg)
  {}
  Init_MissionState_error_code progress_pct(::agv_interfaces::msg::MissionState::_progress_pct_type arg)
  {
    msg_.progress_pct = std::move(arg);
    return Init_MissionState_error_code(msg_);
  }

private:
  ::agv_interfaces::msg::MissionState msg_;
};

class Init_MissionState_current_station
{
public:
  explicit Init_MissionState_current_station(::agv_interfaces::msg::MissionState & msg)
  : msg_(msg)
  {}
  Init_MissionState_progress_pct current_station(::agv_interfaces::msg::MissionState::_current_station_type arg)
  {
    msg_.current_station = std::move(arg);
    return Init_MissionState_progress_pct(msg_);
  }

private:
  ::agv_interfaces::msg::MissionState msg_;
};

class Init_MissionState_total_steps
{
public:
  explicit Init_MissionState_total_steps(::agv_interfaces::msg::MissionState & msg)
  : msg_(msg)
  {}
  Init_MissionState_current_station total_steps(::agv_interfaces::msg::MissionState::_total_steps_type arg)
  {
    msg_.total_steps = std::move(arg);
    return Init_MissionState_current_station(msg_);
  }

private:
  ::agv_interfaces::msg::MissionState msg_;
};

class Init_MissionState_current_step_index
{
public:
  explicit Init_MissionState_current_step_index(::agv_interfaces::msg::MissionState & msg)
  : msg_(msg)
  {}
  Init_MissionState_total_steps current_step_index(::agv_interfaces::msg::MissionState::_current_step_index_type arg)
  {
    msg_.current_step_index = std::move(arg);
    return Init_MissionState_total_steps(msg_);
  }

private:
  ::agv_interfaces::msg::MissionState msg_;
};

class Init_MissionState_state
{
public:
  explicit Init_MissionState_state(::agv_interfaces::msg::MissionState & msg)
  : msg_(msg)
  {}
  Init_MissionState_current_step_index state(::agv_interfaces::msg::MissionState::_state_type arg)
  {
    msg_.state = std::move(arg);
    return Init_MissionState_current_step_index(msg_);
  }

private:
  ::agv_interfaces::msg::MissionState msg_;
};

class Init_MissionState_source
{
public:
  explicit Init_MissionState_source(::agv_interfaces::msg::MissionState & msg)
  : msg_(msg)
  {}
  Init_MissionState_state source(::agv_interfaces::msg::MissionState::_source_type arg)
  {
    msg_.source = std::move(arg);
    return Init_MissionState_state(msg_);
  }

private:
  ::agv_interfaces::msg::MissionState msg_;
};

class Init_MissionState_order_type
{
public:
  explicit Init_MissionState_order_type(::agv_interfaces::msg::MissionState & msg)
  : msg_(msg)
  {}
  Init_MissionState_source order_type(::agv_interfaces::msg::MissionState::_order_type_type arg)
  {
    msg_.order_type = std::move(arg);
    return Init_MissionState_source(msg_);
  }

private:
  ::agv_interfaces::msg::MissionState msg_;
};

class Init_MissionState_order_id
{
public:
  explicit Init_MissionState_order_id(::agv_interfaces::msg::MissionState & msg)
  : msg_(msg)
  {}
  Init_MissionState_order_type order_id(::agv_interfaces::msg::MissionState::_order_id_type arg)
  {
    msg_.order_id = std::move(arg);
    return Init_MissionState_order_type(msg_);
  }

private:
  ::agv_interfaces::msg::MissionState msg_;
};

class Init_MissionState_header
{
public:
  Init_MissionState_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_MissionState_order_id header(::agv_interfaces::msg::MissionState::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_MissionState_order_id(msg_);
  }

private:
  ::agv_interfaces::msg::MissionState msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::agv_interfaces::msg::MissionState>()
{
  return agv_interfaces::msg::builder::Init_MissionState_header();
}

}  // namespace agv_interfaces

#endif  // AGV_INTERFACES__MSG__DETAIL__MISSION_STATE__BUILDER_HPP_
