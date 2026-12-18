// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from agv_interfaces:srv/TransferCommand.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/srv/transfer_command.hpp"


#ifndef AGV_INTERFACES__SRV__DETAIL__TRANSFER_COMMAND__TRAITS_HPP_
#define AGV_INTERFACES__SRV__DETAIL__TRANSFER_COMMAND__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "agv_interfaces/srv/detail/transfer_command__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

namespace agv_interfaces
{

namespace srv
{

inline void to_flow_style_yaml(
  const TransferCommand_Request & msg,
  std::ostream & out)
{
  out << "{";
  // member: order_id
  {
    out << "order_id: ";
    rosidl_generator_traits::value_to_yaml(msg.order_id, out);
    out << ", ";
  }

  // member: station_id
  {
    out << "station_id: ";
    rosidl_generator_traits::value_to_yaml(msg.station_id, out);
    out << ", ";
  }

  // member: action
  {
    out << "action: ";
    rosidl_generator_traits::value_to_yaml(msg.action, out);
    out << ", ";
  }

  // member: pallet_id
  {
    out << "pallet_id: ";
    rosidl_generator_traits::value_to_yaml(msg.pallet_id, out);
    out << ", ";
  }

  // member: timeout_s
  {
    out << "timeout_s: ";
    rosidl_generator_traits::value_to_yaml(msg.timeout_s, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const TransferCommand_Request & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: order_id
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "order_id: ";
    rosidl_generator_traits::value_to_yaml(msg.order_id, out);
    out << "\n";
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

  // member: action
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "action: ";
    rosidl_generator_traits::value_to_yaml(msg.action, out);
    out << "\n";
  }

  // member: pallet_id
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "pallet_id: ";
    rosidl_generator_traits::value_to_yaml(msg.pallet_id, out);
    out << "\n";
  }

  // member: timeout_s
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "timeout_s: ";
    rosidl_generator_traits::value_to_yaml(msg.timeout_s, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const TransferCommand_Request & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace srv

}  // namespace agv_interfaces

namespace rosidl_generator_traits
{

[[deprecated("use agv_interfaces::srv::to_block_style_yaml() instead")]]
inline void to_yaml(
  const agv_interfaces::srv::TransferCommand_Request & msg,
  std::ostream & out, size_t indentation = 0)
{
  agv_interfaces::srv::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use agv_interfaces::srv::to_yaml() instead")]]
inline std::string to_yaml(const agv_interfaces::srv::TransferCommand_Request & msg)
{
  return agv_interfaces::srv::to_yaml(msg);
}

template<>
inline const char * data_type<agv_interfaces::srv::TransferCommand_Request>()
{
  return "agv_interfaces::srv::TransferCommand_Request";
}

template<>
inline const char * name<agv_interfaces::srv::TransferCommand_Request>()
{
  return "agv_interfaces/srv/TransferCommand_Request";
}

template<>
struct has_fixed_size<agv_interfaces::srv::TransferCommand_Request>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<agv_interfaces::srv::TransferCommand_Request>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<agv_interfaces::srv::TransferCommand_Request>
  : std::true_type {};

}  // namespace rosidl_generator_traits

namespace agv_interfaces
{

namespace srv
{

inline void to_flow_style_yaml(
  const TransferCommand_Response & msg,
  std::ostream & out)
{
  out << "{";
  // member: accepted
  {
    out << "accepted: ";
    rosidl_generator_traits::value_to_yaml(msg.accepted, out);
    out << ", ";
  }

  // member: reason
  {
    out << "reason: ";
    rosidl_generator_traits::value_to_yaml(msg.reason, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const TransferCommand_Response & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: accepted
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "accepted: ";
    rosidl_generator_traits::value_to_yaml(msg.accepted, out);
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
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const TransferCommand_Response & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace srv

}  // namespace agv_interfaces

namespace rosidl_generator_traits
{

[[deprecated("use agv_interfaces::srv::to_block_style_yaml() instead")]]
inline void to_yaml(
  const agv_interfaces::srv::TransferCommand_Response & msg,
  std::ostream & out, size_t indentation = 0)
{
  agv_interfaces::srv::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use agv_interfaces::srv::to_yaml() instead")]]
inline std::string to_yaml(const agv_interfaces::srv::TransferCommand_Response & msg)
{
  return agv_interfaces::srv::to_yaml(msg);
}

template<>
inline const char * data_type<agv_interfaces::srv::TransferCommand_Response>()
{
  return "agv_interfaces::srv::TransferCommand_Response";
}

template<>
inline const char * name<agv_interfaces::srv::TransferCommand_Response>()
{
  return "agv_interfaces/srv/TransferCommand_Response";
}

template<>
struct has_fixed_size<agv_interfaces::srv::TransferCommand_Response>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<agv_interfaces::srv::TransferCommand_Response>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<agv_interfaces::srv::TransferCommand_Response>
  : std::true_type {};

}  // namespace rosidl_generator_traits

// Include directives for member types
// Member 'info'
#include "service_msgs/msg/detail/service_event_info__traits.hpp"

namespace agv_interfaces
{

namespace srv
{

inline void to_flow_style_yaml(
  const TransferCommand_Event & msg,
  std::ostream & out)
{
  out << "{";
  // member: info
  {
    out << "info: ";
    to_flow_style_yaml(msg.info, out);
    out << ", ";
  }

  // member: request
  {
    if (msg.request.size() == 0) {
      out << "request: []";
    } else {
      out << "request: [";
      size_t pending_items = msg.request.size();
      for (auto item : msg.request) {
        to_flow_style_yaml(item, out);
        if (--pending_items > 0) {
          out << ", ";
        }
      }
      out << "]";
    }
    out << ", ";
  }

  // member: response
  {
    if (msg.response.size() == 0) {
      out << "response: []";
    } else {
      out << "response: [";
      size_t pending_items = msg.response.size();
      for (auto item : msg.response) {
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
  const TransferCommand_Event & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: info
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "info:\n";
    to_block_style_yaml(msg.info, out, indentation + 2);
  }

  // member: request
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.request.size() == 0) {
      out << "request: []\n";
    } else {
      out << "request:\n";
      for (auto item : msg.request) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "-\n";
        to_block_style_yaml(item, out, indentation + 2);
      }
    }
  }

  // member: response
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.response.size() == 0) {
      out << "response: []\n";
    } else {
      out << "response:\n";
      for (auto item : msg.response) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "-\n";
        to_block_style_yaml(item, out, indentation + 2);
      }
    }
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const TransferCommand_Event & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace srv

}  // namespace agv_interfaces

namespace rosidl_generator_traits
{

[[deprecated("use agv_interfaces::srv::to_block_style_yaml() instead")]]
inline void to_yaml(
  const agv_interfaces::srv::TransferCommand_Event & msg,
  std::ostream & out, size_t indentation = 0)
{
  agv_interfaces::srv::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use agv_interfaces::srv::to_yaml() instead")]]
inline std::string to_yaml(const agv_interfaces::srv::TransferCommand_Event & msg)
{
  return agv_interfaces::srv::to_yaml(msg);
}

template<>
inline const char * data_type<agv_interfaces::srv::TransferCommand_Event>()
{
  return "agv_interfaces::srv::TransferCommand_Event";
}

template<>
inline const char * name<agv_interfaces::srv::TransferCommand_Event>()
{
  return "agv_interfaces/srv/TransferCommand_Event";
}

template<>
struct has_fixed_size<agv_interfaces::srv::TransferCommand_Event>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<agv_interfaces::srv::TransferCommand_Event>
  : std::integral_constant<bool, has_bounded_size<agv_interfaces::srv::TransferCommand_Request>::value && has_bounded_size<agv_interfaces::srv::TransferCommand_Response>::value && has_bounded_size<service_msgs::msg::ServiceEventInfo>::value> {};

template<>
struct is_message<agv_interfaces::srv::TransferCommand_Event>
  : std::true_type {};

}  // namespace rosidl_generator_traits

namespace rosidl_generator_traits
{

template<>
inline const char * data_type<agv_interfaces::srv::TransferCommand>()
{
  return "agv_interfaces::srv::TransferCommand";
}

template<>
inline const char * name<agv_interfaces::srv::TransferCommand>()
{
  return "agv_interfaces/srv/TransferCommand";
}

template<>
struct has_fixed_size<agv_interfaces::srv::TransferCommand>
  : std::integral_constant<
    bool,
    has_fixed_size<agv_interfaces::srv::TransferCommand_Request>::value &&
    has_fixed_size<agv_interfaces::srv::TransferCommand_Response>::value
  >
{
};

template<>
struct has_bounded_size<agv_interfaces::srv::TransferCommand>
  : std::integral_constant<
    bool,
    has_bounded_size<agv_interfaces::srv::TransferCommand_Request>::value &&
    has_bounded_size<agv_interfaces::srv::TransferCommand_Response>::value
  >
{
};

template<>
struct is_service<agv_interfaces::srv::TransferCommand>
  : std::true_type
{
};

template<>
struct is_service_request<agv_interfaces::srv::TransferCommand_Request>
  : std::true_type
{
};

template<>
struct is_service_response<agv_interfaces::srv::TransferCommand_Response>
  : std::true_type
{
};

}  // namespace rosidl_generator_traits

#endif  // AGV_INTERFACES__SRV__DETAIL__TRANSFER_COMMAND__TRAITS_HPP_
