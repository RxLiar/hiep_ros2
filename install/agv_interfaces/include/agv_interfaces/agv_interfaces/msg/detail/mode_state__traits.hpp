// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from agv_interfaces:msg/ModeState.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/mode_state.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__MODE_STATE__TRAITS_HPP_
#define AGV_INTERFACES__MSG__DETAIL__MODE_STATE__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "agv_interfaces/msg/detail/mode_state__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__traits.hpp"

namespace agv_interfaces
{

namespace msg
{

inline void to_flow_style_yaml(
  const ModeState & msg,
  std::ostream & out)
{
  out << "{";
  // member: header
  {
    out << "header: ";
    to_flow_style_yaml(msg.header, out);
    out << ", ";
  }

  // member: mode
  {
    out << "mode: ";
    rosidl_generator_traits::value_to_yaml(msg.mode, out);
    out << ", ";
  }

  // member: requested_mode
  {
    out << "requested_mode: ";
    rosidl_generator_traits::value_to_yaml(msg.requested_mode, out);
    out << ", ";
  }

  // member: transition_allowed
  {
    out << "transition_allowed: ";
    rosidl_generator_traits::value_to_yaml(msg.transition_allowed, out);
    out << ", ";
  }

  // member: reason
  {
    out << "reason: ";
    rosidl_generator_traits::value_to_yaml(msg.reason, out);
    out << ", ";
  }

  // member: blocking_errors
  {
    if (msg.blocking_errors.size() == 0) {
      out << "blocking_errors: []";
    } else {
      out << "blocking_errors: [";
      size_t pending_items = msg.blocking_errors.size();
      for (auto item : msg.blocking_errors) {
        rosidl_generator_traits::value_to_yaml(item, out);
        if (--pending_items > 0) {
          out << ", ";
        }
      }
      out << "]";
    }
    out << ", ";
  }

  // member: dispatch_authority
  {
    out << "dispatch_authority: ";
    rosidl_generator_traits::value_to_yaml(msg.dispatch_authority, out);
    out << ", ";
  }

  // member: authority_owner
  {
    out << "authority_owner: ";
    rosidl_generator_traits::value_to_yaml(msg.authority_owner, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const ModeState & msg,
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

  // member: mode
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "mode: ";
    rosidl_generator_traits::value_to_yaml(msg.mode, out);
    out << "\n";
  }

  // member: requested_mode
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "requested_mode: ";
    rosidl_generator_traits::value_to_yaml(msg.requested_mode, out);
    out << "\n";
  }

  // member: transition_allowed
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "transition_allowed: ";
    rosidl_generator_traits::value_to_yaml(msg.transition_allowed, out);
    out << "\n";
  }

  // member: reason
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "reason: ";
    rosidl_generator_traits::value_to_yaml(msg.reason, out);
    out << "\n";
  }

  // member: blocking_errors
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.blocking_errors.size() == 0) {
      out << "blocking_errors: []\n";
    } else {
      out << "blocking_errors:\n";
      for (auto item : msg.blocking_errors) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "- ";
        rosidl_generator_traits::value_to_yaml(item, out);
        out << "\n";
      }
    }
  }

  // member: dispatch_authority
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "dispatch_authority: ";
    rosidl_generator_traits::value_to_yaml(msg.dispatch_authority, out);
    out << "\n";
  }

  // member: authority_owner
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "authority_owner: ";
    rosidl_generator_traits::value_to_yaml(msg.authority_owner, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const ModeState & msg, bool use_flow_style = false)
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
  const agv_interfaces::msg::ModeState & msg,
  std::ostream & out, size_t indentation = 0)
{
  agv_interfaces::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use agv_interfaces::msg::to_yaml() instead")]]
inline std::string to_yaml(const agv_interfaces::msg::ModeState & msg)
{
  return agv_interfaces::msg::to_yaml(msg);
}

template<>
inline const char * data_type<agv_interfaces::msg::ModeState>()
{
  return "agv_interfaces::msg::ModeState";
}

template<>
inline const char * name<agv_interfaces::msg::ModeState>()
{
  return "agv_interfaces/msg/ModeState";
}

template<>
struct has_fixed_size<agv_interfaces::msg::ModeState>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<agv_interfaces::msg::ModeState>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<agv_interfaces::msg::ModeState>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // AGV_INTERFACES__MSG__DETAIL__MODE_STATE__TRAITS_HPP_
