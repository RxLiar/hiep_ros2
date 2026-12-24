// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from agv_interfaces:msg/PioState.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/pio_state.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__PIO_STATE__TRAITS_HPP_
#define AGV_INTERFACES__MSG__DETAIL__PIO_STATE__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "agv_interfaces/msg/detail/pio_state__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__traits.hpp"

namespace agv_interfaces
{

namespace msg
{

inline void to_flow_style_yaml(
  const PioState & msg,
  std::ostream & out)
{
  out << "{";
  // member: header
  {
    out << "header: ";
    to_flow_style_yaml(msg.header, out);
    out << ", ";
  }

  // member: station_id
  {
    out << "station_id: ";
    rosidl_generator_traits::value_to_yaml(msg.station_id, out);
    out << ", ";
  }

  // member: valid
  {
    out << "valid: ";
    rosidl_generator_traits::value_to_yaml(msg.valid, out);
    out << ", ";
  }

  // member: es_ok
  {
    out << "es_ok: ";
    rosidl_generator_traits::value_to_yaml(msg.es_ok, out);
    out << ", ";
  }

  // member: ho_avbl
  {
    out << "ho_avbl: ";
    rosidl_generator_traits::value_to_yaml(msg.ho_avbl, out);
    out << ", ";
  }

  // member: l_req
  {
    out << "l_req: ";
    rosidl_generator_traits::value_to_yaml(msg.l_req, out);
    out << ", ";
  }

  // member: u_req
  {
    out << "u_req: ";
    rosidl_generator_traits::value_to_yaml(msg.u_req, out);
    out << ", ";
  }

  // member: ready
  {
    out << "ready: ";
    rosidl_generator_traits::value_to_yaml(msg.ready, out);
    out << ", ";
  }

  // member: tr_req
  {
    out << "tr_req: ";
    rosidl_generator_traits::value_to_yaml(msg.tr_req, out);
    out << ", ";
  }

  // member: busy
  {
    out << "busy: ";
    rosidl_generator_traits::value_to_yaml(msg.busy, out);
    out << ", ";
  }

  // member: compt
  {
    out << "compt: ";
    rosidl_generator_traits::value_to_yaml(msg.compt, out);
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
  const PioState & msg,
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

  // member: station_id
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "station_id: ";
    rosidl_generator_traits::value_to_yaml(msg.station_id, out);
    out << "\n";
  }

  // member: valid
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "valid: ";
    rosidl_generator_traits::value_to_yaml(msg.valid, out);
    out << "\n";
  }

  // member: es_ok
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "es_ok: ";
    rosidl_generator_traits::value_to_yaml(msg.es_ok, out);
    out << "\n";
  }

  // member: ho_avbl
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "ho_avbl: ";
    rosidl_generator_traits::value_to_yaml(msg.ho_avbl, out);
    out << "\n";
  }

  // member: l_req
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "l_req: ";
    rosidl_generator_traits::value_to_yaml(msg.l_req, out);
    out << "\n";
  }

  // member: u_req
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "u_req: ";
    rosidl_generator_traits::value_to_yaml(msg.u_req, out);
    out << "\n";
  }

  // member: ready
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "ready: ";
    rosidl_generator_traits::value_to_yaml(msg.ready, out);
    out << "\n";
  }

  // member: tr_req
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "tr_req: ";
    rosidl_generator_traits::value_to_yaml(msg.tr_req, out);
    out << "\n";
  }

  // member: busy
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "busy: ";
    rosidl_generator_traits::value_to_yaml(msg.busy, out);
    out << "\n";
  }

  // member: compt
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "compt: ";
    rosidl_generator_traits::value_to_yaml(msg.compt, out);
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

inline std::string to_yaml(const PioState & msg, bool use_flow_style = false)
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
  const agv_interfaces::msg::PioState & msg,
  std::ostream & out, size_t indentation = 0)
{
  agv_interfaces::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use agv_interfaces::msg::to_yaml() instead")]]
inline std::string to_yaml(const agv_interfaces::msg::PioState & msg)
{
  return agv_interfaces::msg::to_yaml(msg);
}

template<>
inline const char * data_type<agv_interfaces::msg::PioState>()
{
  return "agv_interfaces::msg::PioState";
}

template<>
inline const char * name<agv_interfaces::msg::PioState>()
{
  return "agv_interfaces/msg/PioState";
}

template<>
struct has_fixed_size<agv_interfaces::msg::PioState>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<agv_interfaces::msg::PioState>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<agv_interfaces::msg::PioState>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // AGV_INTERFACES__MSG__DETAIL__PIO_STATE__TRAITS_HPP_
