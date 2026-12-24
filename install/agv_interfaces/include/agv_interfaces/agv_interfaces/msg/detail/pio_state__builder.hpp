// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from agv_interfaces:msg/PioState.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/pio_state.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__PIO_STATE__BUILDER_HPP_
#define AGV_INTERFACES__MSG__DETAIL__PIO_STATE__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "agv_interfaces/msg/detail/pio_state__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace agv_interfaces
{

namespace msg
{

namespace builder
{

class Init_PioState_detail
{
public:
  explicit Init_PioState_detail(::agv_interfaces::msg::PioState & msg)
  : msg_(msg)
  {}
  ::agv_interfaces::msg::PioState detail(::agv_interfaces::msg::PioState::_detail_type arg)
  {
    msg_.detail = std::move(arg);
    return std::move(msg_);
  }

private:
  ::agv_interfaces::msg::PioState msg_;
};

class Init_PioState_compt
{
public:
  explicit Init_PioState_compt(::agv_interfaces::msg::PioState & msg)
  : msg_(msg)
  {}
  Init_PioState_detail compt(::agv_interfaces::msg::PioState::_compt_type arg)
  {
    msg_.compt = std::move(arg);
    return Init_PioState_detail(msg_);
  }

private:
  ::agv_interfaces::msg::PioState msg_;
};

class Init_PioState_busy
{
public:
  explicit Init_PioState_busy(::agv_interfaces::msg::PioState & msg)
  : msg_(msg)
  {}
  Init_PioState_compt busy(::agv_interfaces::msg::PioState::_busy_type arg)
  {
    msg_.busy = std::move(arg);
    return Init_PioState_compt(msg_);
  }

private:
  ::agv_interfaces::msg::PioState msg_;
};

class Init_PioState_tr_req
{
public:
  explicit Init_PioState_tr_req(::agv_interfaces::msg::PioState & msg)
  : msg_(msg)
  {}
  Init_PioState_busy tr_req(::agv_interfaces::msg::PioState::_tr_req_type arg)
  {
    msg_.tr_req = std::move(arg);
    return Init_PioState_busy(msg_);
  }

private:
  ::agv_interfaces::msg::PioState msg_;
};

class Init_PioState_ready
{
public:
  explicit Init_PioState_ready(::agv_interfaces::msg::PioState & msg)
  : msg_(msg)
  {}
  Init_PioState_tr_req ready(::agv_interfaces::msg::PioState::_ready_type arg)
  {
    msg_.ready = std::move(arg);
    return Init_PioState_tr_req(msg_);
  }

private:
  ::agv_interfaces::msg::PioState msg_;
};

class Init_PioState_u_req
{
public:
  explicit Init_PioState_u_req(::agv_interfaces::msg::PioState & msg)
  : msg_(msg)
  {}
  Init_PioState_ready u_req(::agv_interfaces::msg::PioState::_u_req_type arg)
  {
    msg_.u_req = std::move(arg);
    return Init_PioState_ready(msg_);
  }

private:
  ::agv_interfaces::msg::PioState msg_;
};

class Init_PioState_l_req
{
public:
  explicit Init_PioState_l_req(::agv_interfaces::msg::PioState & msg)
  : msg_(msg)
  {}
  Init_PioState_u_req l_req(::agv_interfaces::msg::PioState::_l_req_type arg)
  {
    msg_.l_req = std::move(arg);
    return Init_PioState_u_req(msg_);
  }

private:
  ::agv_interfaces::msg::PioState msg_;
};

class Init_PioState_ho_avbl
{
public:
  explicit Init_PioState_ho_avbl(::agv_interfaces::msg::PioState & msg)
  : msg_(msg)
  {}
  Init_PioState_l_req ho_avbl(::agv_interfaces::msg::PioState::_ho_avbl_type arg)
  {
    msg_.ho_avbl = std::move(arg);
    return Init_PioState_l_req(msg_);
  }

private:
  ::agv_interfaces::msg::PioState msg_;
};

class Init_PioState_es_ok
{
public:
  explicit Init_PioState_es_ok(::agv_interfaces::msg::PioState & msg)
  : msg_(msg)
  {}
  Init_PioState_ho_avbl es_ok(::agv_interfaces::msg::PioState::_es_ok_type arg)
  {
    msg_.es_ok = std::move(arg);
    return Init_PioState_ho_avbl(msg_);
  }

private:
  ::agv_interfaces::msg::PioState msg_;
};

class Init_PioState_valid
{
public:
  explicit Init_PioState_valid(::agv_interfaces::msg::PioState & msg)
  : msg_(msg)
  {}
  Init_PioState_es_ok valid(::agv_interfaces::msg::PioState::_valid_type arg)
  {
    msg_.valid = std::move(arg);
    return Init_PioState_es_ok(msg_);
  }

private:
  ::agv_interfaces::msg::PioState msg_;
};

class Init_PioState_station_id
{
public:
  explicit Init_PioState_station_id(::agv_interfaces::msg::PioState & msg)
  : msg_(msg)
  {}
  Init_PioState_valid station_id(::agv_interfaces::msg::PioState::_station_id_type arg)
  {
    msg_.station_id = std::move(arg);
    return Init_PioState_valid(msg_);
  }

private:
  ::agv_interfaces::msg::PioState msg_;
};

class Init_PioState_header
{
public:
  Init_PioState_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_PioState_station_id header(::agv_interfaces::msg::PioState::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_PioState_station_id(msg_);
  }

private:
  ::agv_interfaces::msg::PioState msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::agv_interfaces::msg::PioState>()
{
  return agv_interfaces::msg::builder::Init_PioState_header();
}

}  // namespace agv_interfaces

#endif  // AGV_INTERFACES__MSG__DETAIL__PIO_STATE__BUILDER_HPP_
