// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from agv_interfaces:msg/PlcIoState.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/plc_io_state.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__PLC_IO_STATE__TRAITS_HPP_
#define AGV_INTERFACES__MSG__DETAIL__PLC_IO_STATE__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "agv_interfaces/msg/detail/plc_io_state__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__traits.hpp"

namespace agv_interfaces
{

namespace msg
{

inline void to_flow_style_yaml(
  const PlcIoState & msg,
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

  // member: estop_hw
  {
    out << "estop_hw: ";
    rosidl_generator_traits::value_to_yaml(msg.estop_hw, out);
    out << ", ";
  }

  // member: start_button
  {
    out << "start_button: ";
    rosidl_generator_traits::value_to_yaml(msg.start_button, out);
    out << ", ";
  }

  // member: stop_button
  {
    out << "stop_button: ";
    rosidl_generator_traits::value_to_yaml(msg.stop_button, out);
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

  // member: cargo_present
  {
    out << "cargo_present: ";
    rosidl_generator_traits::value_to_yaml(msg.cargo_present, out);
    out << ", ";
  }

  // member: tower_light_mask
  {
    out << "tower_light_mask: ";
    rosidl_generator_traits::value_to_yaml(msg.tower_light_mask, out);
    out << ", ";
  }

  // member: sensor_mask
  {
    out << "sensor_mask: ";
    rosidl_generator_traits::value_to_yaml(msg.sensor_mask, out);
    out << ", ";
  }

  // member: pio_in_mask
  {
    out << "pio_in_mask: ";
    rosidl_generator_traits::value_to_yaml(msg.pio_in_mask, out);
    out << ", ";
  }

  // member: pio_out_mask
  {
    out << "pio_out_mask: ";
    rosidl_generator_traits::value_to_yaml(msg.pio_out_mask, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const PlcIoState & msg,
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

  // member: estop_hw
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "estop_hw: ";
    rosidl_generator_traits::value_to_yaml(msg.estop_hw, out);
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

  // member: stop_button
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "stop_button: ";
    rosidl_generator_traits::value_to_yaml(msg.stop_button, out);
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

  // member: cargo_present
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "cargo_present: ";
    rosidl_generator_traits::value_to_yaml(msg.cargo_present, out);
    out << "\n";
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

  // member: sensor_mask
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "sensor_mask: ";
    rosidl_generator_traits::value_to_yaml(msg.sensor_mask, out);
    out << "\n";
  }

  // member: pio_in_mask
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "pio_in_mask: ";
    rosidl_generator_traits::value_to_yaml(msg.pio_in_mask, out);
    out << "\n";
  }

  // member: pio_out_mask
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "pio_out_mask: ";
    rosidl_generator_traits::value_to_yaml(msg.pio_out_mask, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const PlcIoState & msg, bool use_flow_style = false)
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
  const agv_interfaces::msg::PlcIoState & msg,
  std::ostream & out, size_t indentation = 0)
{
  agv_interfaces::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use agv_interfaces::msg::to_yaml() instead")]]
inline std::string to_yaml(const agv_interfaces::msg::PlcIoState & msg)
{
  return agv_interfaces::msg::to_yaml(msg);
}

template<>
inline const char * data_type<agv_interfaces::msg::PlcIoState>()
{
  return "agv_interfaces::msg::PlcIoState";
}

template<>
inline const char * name<agv_interfaces::msg::PlcIoState>()
{
  return "agv_interfaces/msg/PlcIoState";
}

template<>
struct has_fixed_size<agv_interfaces::msg::PlcIoState>
  : std::integral_constant<bool, has_fixed_size<std_msgs::msg::Header>::value> {};

template<>
struct has_bounded_size<agv_interfaces::msg::PlcIoState>
  : std::integral_constant<bool, has_bounded_size<std_msgs::msg::Header>::value> {};

template<>
struct is_message<agv_interfaces::msg::PlcIoState>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // AGV_INTERFACES__MSG__DETAIL__PLC_IO_STATE__TRAITS_HPP_
