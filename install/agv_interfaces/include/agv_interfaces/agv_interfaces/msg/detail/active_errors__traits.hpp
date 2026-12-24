// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from agv_interfaces:msg/ActiveErrors.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/active_errors.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__ACTIVE_ERRORS__TRAITS_HPP_
#define AGV_INTERFACES__MSG__DETAIL__ACTIVE_ERRORS__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "agv_interfaces/msg/detail/active_errors__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__traits.hpp"
// Member 'errors'
#include "agv_interfaces/msg/detail/error_event__traits.hpp"

namespace agv_interfaces
{

namespace msg
{

inline void to_flow_style_yaml(
  const ActiveErrors & msg,
  std::ostream & out)
{
  out << "{";
  // member: header
  {
    out << "header: ";
    to_flow_style_yaml(msg.header, out);
    out << ", ";
  }

  // member: errors
  {
    if (msg.errors.size() == 0) {
      out << "errors: []";
    } else {
      out << "errors: [";
      size_t pending_items = msg.errors.size();
      for (auto item : msg.errors) {
        to_flow_style_yaml(item, out);
        if (--pending_items > 0) {
          out << ", ";
        }
      }
      out << "]";
    }
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const ActiveErrors & msg,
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

  // member: errors
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.errors.size() == 0) {
      out << "errors: []\n";
    } else {
      out << "errors:\n";
      for (auto item : msg.errors) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "-\n";
        to_block_style_yaml(item, out, indentation + 2);
      }
    }
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const ActiveErrors & msg, bool use_flow_style = false)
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
  const agv_interfaces::msg::ActiveErrors & msg,
  std::ostream & out, size_t indentation = 0)
{
  agv_interfaces::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use agv_interfaces::msg::to_yaml() instead")]]
inline std::string to_yaml(const agv_interfaces::msg::ActiveErrors & msg)
{
  return agv_interfaces::msg::to_yaml(msg);
}

template<>
inline const char * data_type<agv_interfaces::msg::ActiveErrors>()
{
  return "agv_interfaces::msg::ActiveErrors";
}

template<>
inline const char * name<agv_interfaces::msg::ActiveErrors>()
{
  return "agv_interfaces/msg/ActiveErrors";
}

template<>
struct has_fixed_size<agv_interfaces::msg::ActiveErrors>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<agv_interfaces::msg::ActiveErrors>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<agv_interfaces::msg::ActiveErrors>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // AGV_INTERFACES__MSG__DETAIL__ACTIVE_ERRORS__TRAITS_HPP_
