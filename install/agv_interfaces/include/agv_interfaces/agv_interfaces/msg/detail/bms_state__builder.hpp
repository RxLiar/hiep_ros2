// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from agv_interfaces:msg/BmsState.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/bms_state.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__BMS_STATE__BUILDER_HPP_
#define AGV_INTERFACES__MSG__DETAIL__BMS_STATE__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "agv_interfaces/msg/detail/bms_state__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace agv_interfaces
{

namespace msg
{

namespace builder
{

class Init_BmsState_fw_version
{
public:
  explicit Init_BmsState_fw_version(::agv_interfaces::msg::BmsState & msg)
  : msg_(msg)
  {}
  ::agv_interfaces::msg::BmsState fw_version(::agv_interfaces::msg::BmsState::_fw_version_type arg)
  {
    msg_.fw_version = std::move(arg);
    return std::move(msg_);
  }

private:
  ::agv_interfaces::msg::BmsState msg_;
};

class Init_BmsState_cells
{
public:
  explicit Init_BmsState_cells(::agv_interfaces::msg::BmsState & msg)
  : msg_(msg)
  {}
  Init_BmsState_fw_version cells(::agv_interfaces::msg::BmsState::_cells_type arg)
  {
    msg_.cells = std::move(arg);
    return Init_BmsState_fw_version(msg_);
  }

private:
  ::agv_interfaces::msg::BmsState msg_;
};

class Init_BmsState_part_number
{
public:
  explicit Init_BmsState_part_number(::agv_interfaces::msg::BmsState & msg)
  : msg_(msg)
  {}
  Init_BmsState_cells part_number(::agv_interfaces::msg::BmsState::_part_number_type arg)
  {
    msg_.part_number = std::move(arg);
    return Init_BmsState_cells(msg_);
  }

private:
  ::agv_interfaces::msg::BmsState msg_;
};

class Init_BmsState_status_bits
{
public:
  explicit Init_BmsState_status_bits(::agv_interfaces::msg::BmsState & msg)
  : msg_(msg)
  {}
  Init_BmsState_part_number status_bits(::agv_interfaces::msg::BmsState::_status_bits_type arg)
  {
    msg_.status_bits = std::move(arg);
    return Init_BmsState_part_number(msg_);
  }

private:
  ::agv_interfaces::msg::BmsState msg_;
};

class Init_BmsState_charging
{
public:
  explicit Init_BmsState_charging(::agv_interfaces::msg::BmsState & msg)
  : msg_(msg)
  {}
  Init_BmsState_status_bits charging(::agv_interfaces::msg::BmsState::_charging_type arg)
  {
    msg_.charging = std::move(arg);
    return Init_BmsState_status_bits(msg_);
  }

private:
  ::agv_interfaces::msg::BmsState msg_;
};

class Init_BmsState_cycles
{
public:
  explicit Init_BmsState_cycles(::agv_interfaces::msg::BmsState & msg)
  : msg_(msg)
  {}
  Init_BmsState_charging cycles(::agv_interfaces::msg::BmsState::_cycles_type arg)
  {
    msg_.cycles = std::move(arg);
    return Init_BmsState_charging(msg_);
  }

private:
  ::agv_interfaces::msg::BmsState msg_;
};

class Init_BmsState_time_to_empty_min
{
public:
  explicit Init_BmsState_time_to_empty_min(::agv_interfaces::msg::BmsState & msg)
  : msg_(msg)
  {}
  Init_BmsState_cycles time_to_empty_min(::agv_interfaces::msg::BmsState::_time_to_empty_min_type arg)
  {
    msg_.time_to_empty_min = std::move(arg);
    return Init_BmsState_cycles(msg_);
  }

private:
  ::agv_interfaces::msg::BmsState msg_;
};

class Init_BmsState_time_to_full_min
{
public:
  explicit Init_BmsState_time_to_full_min(::agv_interfaces::msg::BmsState & msg)
  : msg_(msg)
  {}
  Init_BmsState_time_to_empty_min time_to_full_min(::agv_interfaces::msg::BmsState::_time_to_full_min_type arg)
  {
    msg_.time_to_full_min = std::move(arg);
    return Init_BmsState_time_to_empty_min(msg_);
  }

private:
  ::agv_interfaces::msg::BmsState msg_;
};

class Init_BmsState_remaining_wh
{
public:
  explicit Init_BmsState_remaining_wh(::agv_interfaces::msg::BmsState & msg)
  : msg_(msg)
  {}
  Init_BmsState_time_to_full_min remaining_wh(::agv_interfaces::msg::BmsState::_remaining_wh_type arg)
  {
    msg_.remaining_wh = std::move(arg);
    return Init_BmsState_time_to_full_min(msg_);
  }

private:
  ::agv_interfaces::msg::BmsState msg_;
};

class Init_BmsState_remaining_ah
{
public:
  explicit Init_BmsState_remaining_ah(::agv_interfaces::msg::BmsState & msg)
  : msg_(msg)
  {}
  Init_BmsState_remaining_wh remaining_ah(::agv_interfaces::msg::BmsState::_remaining_ah_type arg)
  {
    msg_.remaining_ah = std::move(arg);
    return Init_BmsState_remaining_wh(msg_);
  }

private:
  ::agv_interfaces::msg::BmsState msg_;
};

class Init_BmsState_soh_pct
{
public:
  explicit Init_BmsState_soh_pct(::agv_interfaces::msg::BmsState & msg)
  : msg_(msg)
  {}
  Init_BmsState_remaining_ah soh_pct(::agv_interfaces::msg::BmsState::_soh_pct_type arg)
  {
    msg_.soh_pct = std::move(arg);
    return Init_BmsState_remaining_ah(msg_);
  }

private:
  ::agv_interfaces::msg::BmsState msg_;
};

class Init_BmsState_soc_pct
{
public:
  explicit Init_BmsState_soc_pct(::agv_interfaces::msg::BmsState & msg)
  : msg_(msg)
  {}
  Init_BmsState_soh_pct soc_pct(::agv_interfaces::msg::BmsState::_soc_pct_type arg)
  {
    msg_.soc_pct = std::move(arg);
    return Init_BmsState_soh_pct(msg_);
  }

private:
  ::agv_interfaces::msg::BmsState msg_;
};

class Init_BmsState_temperature_c
{
public:
  explicit Init_BmsState_temperature_c(::agv_interfaces::msg::BmsState & msg)
  : msg_(msg)
  {}
  Init_BmsState_soc_pct temperature_c(::agv_interfaces::msg::BmsState::_temperature_c_type arg)
  {
    msg_.temperature_c = std::move(arg);
    return Init_BmsState_soc_pct(msg_);
  }

private:
  ::agv_interfaces::msg::BmsState msg_;
};

class Init_BmsState_current_a
{
public:
  explicit Init_BmsState_current_a(::agv_interfaces::msg::BmsState & msg)
  : msg_(msg)
  {}
  Init_BmsState_temperature_c current_a(::agv_interfaces::msg::BmsState::_current_a_type arg)
  {
    msg_.current_a = std::move(arg);
    return Init_BmsState_temperature_c(msg_);
  }

private:
  ::agv_interfaces::msg::BmsState msg_;
};

class Init_BmsState_voltage_v
{
public:
  explicit Init_BmsState_voltage_v(::agv_interfaces::msg::BmsState & msg)
  : msg_(msg)
  {}
  Init_BmsState_current_a voltage_v(::agv_interfaces::msg::BmsState::_voltage_v_type arg)
  {
    msg_.voltage_v = std::move(arg);
    return Init_BmsState_current_a(msg_);
  }

private:
  ::agv_interfaces::msg::BmsState msg_;
};

class Init_BmsState_error_count
{
public:
  explicit Init_BmsState_error_count(::agv_interfaces::msg::BmsState & msg)
  : msg_(msg)
  {}
  Init_BmsState_voltage_v error_count(::agv_interfaces::msg::BmsState::_error_count_type arg)
  {
    msg_.error_count = std::move(arg);
    return Init_BmsState_voltage_v(msg_);
  }

private:
  ::agv_interfaces::msg::BmsState msg_;
};

class Init_BmsState_tx_count
{
public:
  explicit Init_BmsState_tx_count(::agv_interfaces::msg::BmsState & msg)
  : msg_(msg)
  {}
  Init_BmsState_error_count tx_count(::agv_interfaces::msg::BmsState::_tx_count_type arg)
  {
    msg_.tx_count = std::move(arg);
    return Init_BmsState_error_count(msg_);
  }

private:
  ::agv_interfaces::msg::BmsState msg_;
};

class Init_BmsState_rx_count
{
public:
  explicit Init_BmsState_rx_count(::agv_interfaces::msg::BmsState & msg)
  : msg_(msg)
  {}
  Init_BmsState_tx_count rx_count(::agv_interfaces::msg::BmsState::_rx_count_type arg)
  {
    msg_.rx_count = std::move(arg);
    return Init_BmsState_tx_count(msg_);
  }

private:
  ::agv_interfaces::msg::BmsState msg_;
};

class Init_BmsState_age_s
{
public:
  explicit Init_BmsState_age_s(::agv_interfaces::msg::BmsState & msg)
  : msg_(msg)
  {}
  Init_BmsState_rx_count age_s(::agv_interfaces::msg::BmsState::_age_s_type arg)
  {
    msg_.age_s = std::move(arg);
    return Init_BmsState_rx_count(msg_);
  }

private:
  ::agv_interfaces::msg::BmsState msg_;
};

class Init_BmsState_detail
{
public:
  explicit Init_BmsState_detail(::agv_interfaces::msg::BmsState & msg)
  : msg_(msg)
  {}
  Init_BmsState_age_s detail(::agv_interfaces::msg::BmsState::_detail_type arg)
  {
    msg_.detail = std::move(arg);
    return Init_BmsState_age_s(msg_);
  }

private:
  ::agv_interfaces::msg::BmsState msg_;
};

class Init_BmsState_transport
{
public:
  explicit Init_BmsState_transport(::agv_interfaces::msg::BmsState & msg)
  : msg_(msg)
  {}
  Init_BmsState_detail transport(::agv_interfaces::msg::BmsState::_transport_type arg)
  {
    msg_.transport = std::move(arg);
    return Init_BmsState_detail(msg_);
  }

private:
  ::agv_interfaces::msg::BmsState msg_;
};

class Init_BmsState_online
{
public:
  explicit Init_BmsState_online(::agv_interfaces::msg::BmsState & msg)
  : msg_(msg)
  {}
  Init_BmsState_transport online(::agv_interfaces::msg::BmsState::_online_type arg)
  {
    msg_.online = std::move(arg);
    return Init_BmsState_transport(msg_);
  }

private:
  ::agv_interfaces::msg::BmsState msg_;
};

class Init_BmsState_header
{
public:
  Init_BmsState_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_BmsState_online header(::agv_interfaces::msg::BmsState::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_BmsState_online(msg_);
  }

private:
  ::agv_interfaces::msg::BmsState msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::agv_interfaces::msg::BmsState>()
{
  return agv_interfaces::msg::builder::Init_BmsState_header();
}

}  // namespace agv_interfaces

#endif  // AGV_INTERFACES__MSG__DETAIL__BMS_STATE__BUILDER_HPP_
