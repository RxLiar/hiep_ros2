// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from agv_interfaces:msg/CommLink.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/comm_link.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__COMM_LINK__TRAITS_HPP_
#define AGV_INTERFACES__MSG__DETAIL__COMM_LINK__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "agv_interfaces/msg/detail/comm_link__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

namespace agv_interfaces
{

namespace msg
{

inline void to_flow_style_yaml(
  const CommLink & msg,
  std::ostream & out)
{
  out << "{";
  // member: name
  {
    out << "name: ";
    rosidl_generator_traits::value_to_yaml(msg.name, out);
    out << ", ";
  }

  // member: protocol
  {
    out << "protocol: ";
    rosidl_generator_traits::value_to_yaml(msg.protocol, out);
    out << ", ";
  }

  // member: state
  {
    out << "state: ";
    rosidl_generator_traits::value_to_yaml(msg.state, out);
    out << ", ";
  }

  // member: last_rx_age_s
  {
    out << "last_rx_age_s: ";
    rosidl_generator_traits::value_to_yaml(msg.last_rx_age_s, out);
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

  // member: latency_ms
  {
    out << "latency_ms: ";
    rosidl_generator_traits::value_to_yaml(msg.latency_ms, out);
    out << ", ";
  }

  // member: last_error_code
  {
    out << "last_error_code: ";
    rosidl_generator_traits::value_to_yaml(msg.last_error_code, out);
    out << ", ";
  }

  // member: detail
  {
    out << "detail: ";
    rosidl_generator_traits::value_to_yaml(msg.detail, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const CommLink & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: name
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "name: ";
    rosidl_generator_traits::value_to_yaml(msg.name, out);
    out << "\n";
  }

  // member: protocol
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "protocol: ";
    rosidl_generator_traits::value_to_yaml(msg.protocol, out);
    out << "\n";
  }

  // member: state
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "state: ";
    rosidl_generator_traits::value_to_yaml(msg.state, out);
    out << "\n";
  }

  // member: last_rx_age_s
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "last_rx_age_s: ";
    rosidl_generator_traits::value_to_yaml(msg.last_rx_age_s, out);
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

  // member: latency_ms
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "latency_ms: ";
    rosidl_generator_traits::value_to_yaml(msg.latency_ms, out);
    out << "\n";
  }

  // member: last_error_code
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "last_error_code: ";
    rosidl_generator_traits::value_to_yaml(msg.last_error_code, out);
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
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const CommLink & msg, bool use_flow_style = false)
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
  const agv_interfaces::msg::CommLink & msg,
  std::ostream & out, size_t indentation = 0)
{
  agv_interfaces::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use agv_interfaces::msg::to_yaml() instead")]]
inline std::string to_yaml(const agv_interfaces::msg::CommLink & msg)
{
  return agv_interfaces::msg::to_yaml(msg);
}

template<>
inline const char * data_type<agv_interfaces::msg::CommLink>()
{
  return "agv_interfaces::msg::CommLink";
}

template<>
inline const char * name<agv_interfaces::msg::CommLink>()
{
  return "agv_interfaces/msg/CommLink";
}

template<>
struct has_fixed_size<agv_interfaces::msg::CommLink>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<agv_interfaces::msg::CommLink>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<agv_interfaces::msg::CommLink>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // AGV_INTERFACES__MSG__DETAIL__COMM_LINK__TRAITS_HPP_
