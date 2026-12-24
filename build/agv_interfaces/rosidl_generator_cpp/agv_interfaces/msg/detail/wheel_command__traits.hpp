// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from agv_interfaces:msg/WheelCommand.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/wheel_command.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__WHEEL_COMMAND__TRAITS_HPP_
#define AGV_INTERFACES__MSG__DETAIL__WHEEL_COMMAND__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "agv_interfaces/msg/detail/wheel_command__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__traits.hpp"

namespace agv_interfaces
{

namespace msg
{

inline void to_flow_style_yaml(
  const WheelCommand & msg,
  std::ostream & out)
{
  out << "{";
  // member: header
  {
    out << "header: ";
    to_flow_style_yaml(msg.header, out);
    out << ", ";
  }

  // member: left_rad_s
  {
    out << "left_rad_s: ";
    rosidl_generator_traits::value_to_yaml(msg.left_rad_s, out);
    out << ", ";
  }

  // member: right_rad_s
  {
    out << "right_rad_s: ";
    rosidl_generator_traits::value_to_yaml(msg.right_rad_s, out);
    out << ", ";
  }

  // member: enable
  {
    out << "enable: ";
    rosidl_generator_traits::value_to_yaml(msg.enable, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const WheelCommand & msg,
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

  // member: left_rad_s
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "left_rad_s: ";
    rosidl_generator_traits::value_to_yaml(msg.left_rad_s, out);
    out << "\n";
  }

  // member: right_rad_s
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "right_rad_s: ";
    rosidl_generator_traits::value_to_yaml(msg.right_rad_s, out);
    out << "\n";
  }

  // member: enable
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "enable: ";
    rosidl_generator_traits::value_to_yaml(msg.enable, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const WheelCommand & msg, bool use_flow_style = false)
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
  const agv_interfaces::msg::WheelCommand & msg,
  std::ostream & out, size_t indentation = 0)
{
  agv_interfaces::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use agv_interfaces::msg::to_yaml() instead")]]
inline std::string to_yaml(const agv_interfaces::msg::WheelCommand & msg)
{
  return agv_interfaces::msg::to_yaml(msg);
}

template<>
inline const char * data_type<agv_interfaces::msg::WheelCommand>()
{
  return "agv_interfaces::msg::WheelCommand";
}

template<>
inline const char * name<agv_interfaces::msg::WheelCommand>()
{
  return "agv_interfaces/msg/WheelCommand";
}

template<>
struct has_fixed_size<agv_interfaces::msg::WheelCommand>
  : std::integral_constant<bool, has_fixed_size<std_msgs::msg::Header>::value> {};

template<>
struct has_bounded_size<agv_interfaces::msg::WheelCommand>
  : std::integral_constant<bool, has_bounded_size<std_msgs::msg::Header>::value> {};

template<>
struct is_message<agv_interfaces::msg::WheelCommand>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // AGV_INTERFACES__MSG__DETAIL__WHEEL_COMMAND__TRAITS_HPP_
