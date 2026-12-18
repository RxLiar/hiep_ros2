// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from agv_interfaces:msg/WheelState.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/wheel_state.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__WHEEL_STATE__TRAITS_HPP_
#define AGV_INTERFACES__MSG__DETAIL__WHEEL_STATE__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "agv_interfaces/msg/detail/wheel_state__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__traits.hpp"

namespace agv_interfaces
{

namespace msg
{

inline void to_flow_style_yaml(
  const WheelState & msg,
  std::ostream & out)
{
  out << "{";
  // member: header
  {
    out << "header: ";
    to_flow_style_yaml(msg.header, out);
    out << ", ";
  }

  // member: left_position_rad
  {
    out << "left_position_rad: ";
    rosidl_generator_traits::value_to_yaml(msg.left_position_rad, out);
    out << ", ";
  }

  // member: right_position_rad
  {
    out << "right_position_rad: ";
    rosidl_generator_traits::value_to_yaml(msg.right_position_rad, out);
    out << ", ";
  }

  // member: left_velocity_rad_s
  {
    out << "left_velocity_rad_s: ";
    rosidl_generator_traits::value_to_yaml(msg.left_velocity_rad_s, out);
    out << ", ";
  }

  // member: right_velocity_rad_s
  {
    out << "right_velocity_rad_s: ";
    rosidl_generator_traits::value_to_yaml(msg.right_velocity_rad_s, out);
    out << ", ";
  }

  // member: left_current_a
  {
    out << "left_current_a: ";
    rosidl_generator_traits::value_to_yaml(msg.left_current_a, out);
    out << ", ";
  }

  // member: right_current_a
  {
    out << "right_current_a: ";
    rosidl_generator_traits::value_to_yaml(msg.right_current_a, out);
    out << ", ";
  }

  // member: left_temperature_c
  {
    out << "left_temperature_c: ";
    rosidl_generator_traits::value_to_yaml(msg.left_temperature_c, out);
    out << ", ";
  }

  // member: right_temperature_c
  {
    out << "right_temperature_c: ";
    rosidl_generator_traits::value_to_yaml(msg.right_temperature_c, out);
    out << ", ";
  }

  // member: left_fault_code
  {
    out << "left_fault_code: ";
    rosidl_generator_traits::value_to_yaml(msg.left_fault_code, out);
    out << ", ";
  }

  // member: right_fault_code
  {
    out << "right_fault_code: ";
    rosidl_generator_traits::value_to_yaml(msg.right_fault_code, out);
    out << ", ";
  }

  // member: enabled
  {
    out << "enabled: ";
    rosidl_generator_traits::value_to_yaml(msg.enabled, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const WheelState & msg,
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

  // member: left_position_rad
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "left_position_rad: ";
    rosidl_generator_traits::value_to_yaml(msg.left_position_rad, out);
    out << "\n";
  }

  // member: right_position_rad
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "right_position_rad: ";
    rosidl_generator_traits::value_to_yaml(msg.right_position_rad, out);
    out << "\n";
  }

  // member: left_velocity_rad_s
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "left_velocity_rad_s: ";
    rosidl_generator_traits::value_to_yaml(msg.left_velocity_rad_s, out);
    out << "\n";
  }

  // member: right_velocity_rad_s
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "right_velocity_rad_s: ";
    rosidl_generator_traits::value_to_yaml(msg.right_velocity_rad_s, out);
    out << "\n";
  }

  // member: left_current_a
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "left_current_a: ";
    rosidl_generator_traits::value_to_yaml(msg.left_current_a, out);
    out << "\n";
  }

  // member: right_current_a
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "right_current_a: ";
    rosidl_generator_traits::value_to_yaml(msg.right_current_a, out);
    out << "\n";
  }

  // member: left_temperature_c
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "left_temperature_c: ";
    rosidl_generator_traits::value_to_yaml(msg.left_temperature_c, out);
    out << "\n";
  }

  // member: right_temperature_c
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "right_temperature_c: ";
    rosidl_generator_traits::value_to_yaml(msg.right_temperature_c, out);
    out << "\n";
  }

  // member: left_fault_code
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "left_fault_code: ";
    rosidl_generator_traits::value_to_yaml(msg.left_fault_code, out);
    out << "\n";
  }

  // member: right_fault_code
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "right_fault_code: ";
    rosidl_generator_traits::value_to_yaml(msg.right_fault_code, out);
    out << "\n";
  }

  // member: enabled
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "enabled: ";
    rosidl_generator_traits::value_to_yaml(msg.enabled, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const WheelState & msg, bool use_flow_style = false)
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
  const agv_interfaces::msg::WheelState & msg,
  std::ostream & out, size_t indentation = 0)
{
  agv_interfaces::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use agv_interfaces::msg::to_yaml() instead")]]
inline std::string to_yaml(const agv_interfaces::msg::WheelState & msg)
{
  return agv_interfaces::msg::to_yaml(msg);
}

template<>
inline const char * data_type<agv_interfaces::msg::WheelState>()
{
  return "agv_interfaces::msg::WheelState";
}

template<>
inline const char * name<agv_interfaces::msg::WheelState>()
{
  return "agv_interfaces/msg/WheelState";
}

template<>
struct has_fixed_size<agv_interfaces::msg::WheelState>
  : std::integral_constant<bool, has_fixed_size<std_msgs::msg::Header>::value> {};

template<>
struct has_bounded_size<agv_interfaces::msg::WheelState>
  : std::integral_constant<bool, has_bounded_size<std_msgs::msg::Header>::value> {};

template<>
struct is_message<agv_interfaces::msg::WheelState>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // AGV_INTERFACES__MSG__DETAIL__WHEEL_STATE__TRAITS_HPP_
