// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from agv_interfaces:msg/BmsState.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/bms_state.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__BMS_STATE__TRAITS_HPP_
#define AGV_INTERFACES__MSG__DETAIL__BMS_STATE__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "agv_interfaces/msg/detail/bms_state__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__traits.hpp"

namespace agv_interfaces
{

namespace msg
{

inline void to_flow_style_yaml(
  const BmsState & msg,
  std::ostream & out)
{
  out << "{";
  // member: header
  {
    out << "header: ";
    to_flow_style_yaml(msg.header, out);
    out << ", ";
  }

  // member: online
  {
    out << "online: ";
    rosidl_generator_traits::value_to_yaml(msg.online, out);
    out << ", ";
  }

  // member: transport
  {
    out << "transport: ";
    rosidl_generator_traits::value_to_yaml(msg.transport, out);
    out << ", ";
  }

  // member: detail
  {
    out << "detail: ";
    rosidl_generator_traits::value_to_yaml(msg.detail, out);
    out << ", ";
  }

  // member: age_s
  {
    out << "age_s: ";
    rosidl_generator_traits::value_to_yaml(msg.age_s, out);
    out << ", ";
  }

  // member: rx_count
  {
    out << "rx_count: ";
    rosidl_generator_traits::value_to_yaml(msg.rx_count, out);
    out << ", ";
  }

  // member: tx_count
  {
    out << "tx_count: ";
    rosidl_generator_traits::value_to_yaml(msg.tx_count, out);
    out << ", ";
  }

  // member: error_count
  {
    out << "error_count: ";
    rosidl_generator_traits::value_to_yaml(msg.error_count, out);
    out << ", ";
  }

  // member: voltage_v
  {
    out << "voltage_v: ";
    rosidl_generator_traits::value_to_yaml(msg.voltage_v, out);
    out << ", ";
  }

  // member: current_a
  {
    out << "current_a: ";
    rosidl_generator_traits::value_to_yaml(msg.current_a, out);
    out << ", ";
  }

  // member: temperature_c
  {
    out << "temperature_c: ";
    rosidl_generator_traits::value_to_yaml(msg.temperature_c, out);
    out << ", ";
  }

  // member: soc_pct
  {
    out << "soc_pct: ";
    rosidl_generator_traits::value_to_yaml(msg.soc_pct, out);
    out << ", ";
  }

  // member: soh_pct
  {
    out << "soh_pct: ";
    rosidl_generator_traits::value_to_yaml(msg.soh_pct, out);
    out << ", ";
  }

  // member: remaining_ah
  {
    out << "remaining_ah: ";
    rosidl_generator_traits::value_to_yaml(msg.remaining_ah, out);
    out << ", ";
  }

  // member: remaining_wh
  {
    out << "remaining_wh: ";
    rosidl_generator_traits::value_to_yaml(msg.remaining_wh, out);
    out << ", ";
  }

  // member: time_to_full_min
  {
    out << "time_to_full_min: ";
    rosidl_generator_traits::value_to_yaml(msg.time_to_full_min, out);
    out << ", ";
  }

  // member: time_to_empty_min
  {
    out << "time_to_empty_min: ";
    rosidl_generator_traits::value_to_yaml(msg.time_to_empty_min, out);
    out << ", ";
  }

  // member: cycles
  {
    out << "cycles: ";
    rosidl_generator_traits::value_to_yaml(msg.cycles, out);
    out << ", ";
  }

  // member: charging
  {
    out << "charging: ";
    rosidl_generator_traits::value_to_yaml(msg.charging, out);
    out << ", ";
  }

  // member: status_bits
  {
    out << "status_bits: ";
    rosidl_generator_traits::value_to_yaml(msg.status_bits, out);
    out << ", ";
  }

  // member: part_number
  {
    out << "part_number: ";
    rosidl_generator_traits::value_to_yaml(msg.part_number, out);
    out << ", ";
  }

  // member: cells
  {
    out << "cells: ";
    rosidl_generator_traits::value_to_yaml(msg.cells, out);
    out << ", ";
  }

  // member: fw_version
  {
    out << "fw_version: ";
    rosidl_generator_traits::value_to_yaml(msg.fw_version, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const BmsState & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: header
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "header:\n";
    to_block_style_yaml(msg.header, out, indentation + 2);
  }

  // member: online
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "online: ";
    rosidl_generator_traits::value_to_yaml(msg.online, out);
    out << "\n";
  }

  // member: transport
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "transport: ";
    rosidl_generator_traits::value_to_yaml(msg.transport, out);
    out << "\n";
  }

  // member: detail
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "detail: ";
    rosidl_generator_traits::value_to_yaml(msg.detail, out);
    out << "\n";
  }

  // member: age_s
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "age_s: ";
    rosidl_generator_traits::value_to_yaml(msg.age_s, out);
    out << "\n";
  }

  // member: rx_count
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "rx_count: ";
    rosidl_generator_traits::value_to_yaml(msg.rx_count, out);
    out << "\n";
  }

  // member: tx_count
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "tx_count: ";
    rosidl_generator_traits::value_to_yaml(msg.tx_count, out);
    out << "\n";
  }

  // member: error_count
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "error_count: ";
    rosidl_generator_traits::value_to_yaml(msg.error_count, out);
    out << "\n";
  }

  // member: voltage_v
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "voltage_v: ";
    rosidl_generator_traits::value_to_yaml(msg.voltage_v, out);
    out << "\n";
  }

  // member: current_a
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "current_a: ";
    rosidl_generator_traits::value_to_yaml(msg.current_a, out);
    out << "\n";
  }

  // member: temperature_c
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "temperature_c: ";
    rosidl_generator_traits::value_to_yaml(msg.temperature_c, out);
    out << "\n";
  }

  // member: soc_pct
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "soc_pct: ";
    rosidl_generator_traits::value_to_yaml(msg.soc_pct, out);
    out << "\n";
  }

  // member: soh_pct
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "soh_pct: ";
    rosidl_generator_traits::value_to_yaml(msg.soh_pct, out);
    out << "\n";
  }

  // member: remaining_ah
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "remaining_ah: ";
    rosidl_generator_traits::value_to_yaml(msg.remaining_ah, out);
    out << "\n";
  }

  // member: remaining_wh
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "remaining_wh: ";
    rosidl_generator_traits::value_to_yaml(msg.remaining_wh, out);
    out << "\n";
  }

  // member: time_to_full_min
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "time_to_full_min: ";
    rosidl_generator_traits::value_to_yaml(msg.time_to_full_min, out);
    out << "\n";
  }

  // member: time_to_empty_min
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "time_to_empty_min: ";
    rosidl_generator_traits::value_to_yaml(msg.time_to_empty_min, out);
    out << "\n";
  }

  // member: cycles
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "cycles: ";
    rosidl_generator_traits::value_to_yaml(msg.cycles, out);
    out << "\n";
  }

  // member: charging
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "charging: ";
    rosidl_generator_traits::value_to_yaml(msg.charging, out);
    out << "\n";
  }

  // member: status_bits
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "status_bits: ";
    rosidl_generator_traits::value_to_yaml(msg.status_bits, out);
    out << "\n";
  }

  // member: part_number
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "part_number: ";
    rosidl_generator_traits::value_to_yaml(msg.part_number, out);
    out << "\n";
  }

  // member: cells
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "cells: ";
    rosidl_generator_traits::value_to_yaml(msg.cells, out);
    out << "\n";
  }

  // member: fw_version
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "fw_version: ";
    rosidl_generator_traits::value_to_yaml(msg.fw_version, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const BmsState & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace msg

}  // namespace agv_interfaces

namespace rosidl_generator_traits
{

[[deprecated("use agv_interfaces::msg::to_block_style_yaml() instead")]]
inline void to_yaml(
  const agv_interfaces::msg::BmsState & msg,
  std::ostream & out, size_t indentation = 0)
{
  agv_interfaces::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use agv_interfaces::msg::to_yaml() instead")]]
inline std::string to_yaml(const agv_interfaces::msg::BmsState & msg)
{
  return agv_interfaces::msg::to_yaml(msg);
}

template<>
inline const char * data_type<agv_interfaces::msg::BmsState>()
{
  return "agv_interfaces::msg::BmsState";
}

template<>
inline const char * name<agv_interfaces::msg::BmsState>()
{
  return "agv_interfaces/msg/BmsState";
}

template<>
struct has_fixed_size<agv_interfaces::msg::BmsState>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<agv_interfaces::msg::BmsState>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<agv_interfaces::msg::BmsState>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // AGV_INTERFACES__MSG__DETAIL__BMS_STATE__TRAITS_HPP_
