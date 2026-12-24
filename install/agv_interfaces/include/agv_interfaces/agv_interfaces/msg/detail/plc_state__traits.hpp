// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from agv_interfaces:msg/PlcState.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/plc_state.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__PLC_STATE__TRAITS_HPP_
#define AGV_INTERFACES__MSG__DETAIL__PLC_STATE__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "agv_interfaces/msg/detail/plc_state__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__traits.hpp"

namespace agv_interfaces
{

namespace msg
{

inline void to_flow_style_yaml(
  const PlcState & msg,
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

  // member: port
  {
    out << "port: ";
    rosidl_generator_traits::value_to_yaml(msg.port, out);
    out << ", ";
  }

  // member: firmware
  {
    out << "firmware: ";
    rosidl_generator_traits::value_to_yaml(msg.firmware, out);
    out << ", ";
  }

  // member: uptime_ms
  {
    out << "uptime_ms: ";
    rosidl_generator_traits::value_to_yaml(msg.uptime_ms, out);
    out << ", ";
  }

  // member: age_s
  {
    out << "age_s: ";
    rosidl_generator_traits::value_to_yaml(msg.age_s, out);
    out << ", ";
  }

  // member: rtt_ms
  {
    out << "rtt_ms: ";
    rosidl_generator_traits::value_to_yaml(msg.rtt_ms, out);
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

  // member: crc_errors_host
  {
    out << "crc_errors_host: ";
    rosidl_generator_traits::value_to_yaml(msg.crc_errors_host, out);
    out << ", ";
  }

  // member: crc_errors_plc
  {
    out << "crc_errors_plc: ";
    rosidl_generator_traits::value_to_yaml(msg.crc_errors_plc, out);
    out << ", ";
  }

  // member: nack_count
  {
    out << "nack_count: ";
    rosidl_generator_traits::value_to_yaml(msg.nack_count, out);
    out << ", ";
  }

  // member: retry_count
  {
    out << "retry_count: ";
    rosidl_generator_traits::value_to_yaml(msg.retry_count, out);
    out << ", ";
  }

  // member: dropped_count
  {
    out << "dropped_count: ";
    rosidl_generator_traits::value_to_yaml(msg.dropped_count, out);
    out << ", ";
  }

  // member: estop
  {
    out << "estop: ";
    rosidl_generator_traits::value_to_yaml(msg.estop, out);
    out << ", ";
  }

  // member: stop_button
  {
    out << "stop_button: ";
    rosidl_generator_traits::value_to_yaml(msg.stop_button, out);
    out << ", ";
  }

  // member: start_button
  {
    out << "start_button: ";
    rosidl_generator_traits::value_to_yaml(msg.start_button, out);
    out << ", ";
  }

  // member: bumper_left
  {
    out << "bumper_left: ";
    rosidl_generator_traits::value_to_yaml(msg.bumper_left, out);
    out << ", ";
  }

  // member: bumper_right
  {
    out << "bumper_right: ";
    rosidl_generator_traits::value_to_yaml(msg.bumper_right, out);
    out << ", ";
  }

  // member: charge_contact
  {
    out << "charge_contact: ";
    rosidl_generator_traits::value_to_yaml(msg.charge_contact, out);
    out << ", ";
  }

  // member: relay_fault
  {
    out << "relay_fault: ";
    rosidl_generator_traits::value_to_yaml(msg.relay_fault, out);
    out << ", ";
  }

  // member: horn
  {
    out << "horn: ";
    rosidl_generator_traits::value_to_yaml(msg.horn, out);
    out << ", ";
  }

  // member: sensor_mask
  {
    out << "sensor_mask: ";
    rosidl_generator_traits::value_to_yaml(msg.sensor_mask, out);
    out << ", ";
  }

  // member: cargo_mask
  {
    out << "cargo_mask: ";
    rosidl_generator_traits::value_to_yaml(msg.cargo_mask, out);
    out << ", ";
  }

  // member: running_mask
  {
    out << "running_mask: ";
    rosidl_generator_traits::value_to_yaml(msg.running_mask, out);
    out << ", ";
  }

  // member: fault_mask
  {
    out << "fault_mask: ";
    rosidl_generator_traits::value_to_yaml(msg.fault_mask, out);
    out << ", ";
  }

  // member: conveyor_mode
  {
    if (msg.conveyor_mode.size() == 0) {
      out << "conveyor_mode: []";
    } else {
      out << "conveyor_mode: [";
      size_t pending_items = msg.conveyor_mode.size();
      for (auto item : msg.conveyor_mode) {
        rosidl_generator_traits::value_to_yaml(item, out);
        if (--pending_items > 0) {
          out << ", ";
        }
      }
      out << "]";
    }
    out << ", ";
  }

  // member: tower_light_mask
  {
    out << "tower_light_mask: ";
    rosidl_generator_traits::value_to_yaml(msg.tower_light_mask, out);
    out << ", ";
  }

  // member: raw_valid
  {
    out << "raw_valid: ";
    rosidl_generator_traits::value_to_yaml(msg.raw_valid, out);
    out << ", ";
  }

  // member: x_mask
  {
    out << "x_mask: ";
    rosidl_generator_traits::value_to_yaml(msg.x_mask, out);
    out << ", ";
  }

  // member: y_mask
  {
    out << "y_mask: ";
    rosidl_generator_traits::value_to_yaml(msg.y_mask, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const PlcState & msg,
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

  // member: port
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "port: ";
    rosidl_generator_traits::value_to_yaml(msg.port, out);
    out << "\n";
  }

  // member: firmware
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "firmware: ";
    rosidl_generator_traits::value_to_yaml(msg.firmware, out);
    out << "\n";
  }

  // member: uptime_ms
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "uptime_ms: ";
    rosidl_generator_traits::value_to_yaml(msg.uptime_ms, out);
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

  // member: rtt_ms
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "rtt_ms: ";
    rosidl_generator_traits::value_to_yaml(msg.rtt_ms, out);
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

  // member: crc_errors_host
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "crc_errors_host: ";
    rosidl_generator_traits::value_to_yaml(msg.crc_errors_host, out);
    out << "\n";
  }

  // member: crc_errors_plc
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "crc_errors_plc: ";
    rosidl_generator_traits::value_to_yaml(msg.crc_errors_plc, out);
    out << "\n";
  }

  // member: nack_count
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "nack_count: ";
    rosidl_generator_traits::value_to_yaml(msg.nack_count, out);
    out << "\n";
  }

  // member: retry_count
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "retry_count: ";
    rosidl_generator_traits::value_to_yaml(msg.retry_count, out);
    out << "\n";
  }

  // member: dropped_count
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "dropped_count: ";
    rosidl_generator_traits::value_to_yaml(msg.dropped_count, out);
    out << "\n";
  }

  // member: estop
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "estop: ";
    rosidl_generator_traits::value_to_yaml(msg.estop, out);
    out << "\n";
  }

  // member: stop_button
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "stop_button: ";
    rosidl_generator_traits::value_to_yaml(msg.stop_button, out);
    out << "\n";
  }

  // member: start_button
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "start_button: ";
    rosidl_generator_traits::value_to_yaml(msg.start_button, out);
    out << "\n";
  }

  // member: bumper_left
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "bumper_left: ";
    rosidl_generator_traits::value_to_yaml(msg.bumper_left, out);
    out << "\n";
  }

  // member: bumper_right
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "bumper_right: ";
    rosidl_generator_traits::value_to_yaml(msg.bumper_right, out);
    out << "\n";
  }

  // member: charge_contact
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "charge_contact: ";
    rosidl_generator_traits::value_to_yaml(msg.charge_contact, out);
    out << "\n";
  }

  // member: relay_fault
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "relay_fault: ";
    rosidl_generator_traits::value_to_yaml(msg.relay_fault, out);
    out << "\n";
  }

  // member: horn
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "horn: ";
    rosidl_generator_traits::value_to_yaml(msg.horn, out);
    out << "\n";
  }

  // member: sensor_mask
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "sensor_mask: ";
    rosidl_generator_traits::value_to_yaml(msg.sensor_mask, out);
    out << "\n";
  }

  // member: cargo_mask
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "cargo_mask: ";
    rosidl_generator_traits::value_to_yaml(msg.cargo_mask, out);
    out << "\n";
  }

  // member: running_mask
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "running_mask: ";
    rosidl_generator_traits::value_to_yaml(msg.running_mask, out);
    out << "\n";
  }

  // member: fault_mask
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "fault_mask: ";
    rosidl_generator_traits::value_to_yaml(msg.fault_mask, out);
    out << "\n";
  }

  // member: conveyor_mode
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.conveyor_mode.size() == 0) {
      out << "conveyor_mode: []\n";
    } else {
      out << "conveyor_mode:\n";
      for (auto item : msg.conveyor_mode) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "- ";
        rosidl_generator_traits::value_to_yaml(item, out);
        out << "\n";
      }
    }
  }

  // member: tower_light_mask
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "tower_light_mask: ";
    rosidl_generator_traits::value_to_yaml(msg.tower_light_mask, out);
    out << "\n";
  }

  // member: raw_valid
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "raw_valid: ";
    rosidl_generator_traits::value_to_yaml(msg.raw_valid, out);
    out << "\n";
  }

  // member: x_mask
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "x_mask: ";
    rosidl_generator_traits::value_to_yaml(msg.x_mask, out);
    out << "\n";
  }

  // member: y_mask
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "y_mask: ";
    rosidl_generator_traits::value_to_yaml(msg.y_mask, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const PlcState & msg, bool use_flow_style = false)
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
  const agv_interfaces::msg::PlcState & msg,
  std::ostream & out, size_t indentation = 0)
{
  agv_interfaces::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use agv_interfaces::msg::to_yaml() instead")]]
inline std::string to_yaml(const agv_interfaces::msg::PlcState & msg)
{
  return agv_interfaces::msg::to_yaml(msg);
}

template<>
inline const char * data_type<agv_interfaces::msg::PlcState>()
{
  return "agv_interfaces::msg::PlcState";
}

template<>
inline const char * name<agv_interfaces::msg::PlcState>()
{
  return "agv_interfaces/msg/PlcState";
}

template<>
struct has_fixed_size<agv_interfaces::msg::PlcState>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<agv_interfaces::msg::PlcState>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<agv_interfaces::msg::PlcState>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // AGV_INTERFACES__MSG__DETAIL__PLC_STATE__TRAITS_HPP_
