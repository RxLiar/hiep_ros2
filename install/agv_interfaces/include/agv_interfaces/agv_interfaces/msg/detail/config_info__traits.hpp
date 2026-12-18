// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from agv_interfaces:msg/ConfigInfo.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/config_info.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__CONFIG_INFO__TRAITS_HPP_
#define AGV_INTERFACES__MSG__DETAIL__CONFIG_INFO__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "agv_interfaces/msg/detail/config_info__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'loaded_at'
#include "builtin_interfaces/msg/detail/time__traits.hpp"

namespace agv_interfaces
{

namespace msg
{

inline void to_flow_style_yaml(
  const ConfigInfo & msg,
  std::ostream & out)
{
  out << "{";
  // member: loaded_at
  {
    out << "loaded_at: ";
    to_flow_style_yaml(msg.loaded_at, out);
    out << ", ";
  }

  // member: schema_version
  {
    out << "schema_version: ";
    rosidl_generator_traits::value_to_yaml(msg.schema_version, out);
    out << ", ";
  }

  // member: model
  {
    out << "model: ";
    rosidl_generator_traits::value_to_yaml(msg.model, out);
    out << ", ";
  }

  // member: robot_name
  {
    out << "robot_name: ";
    rosidl_generator_traits::value_to_yaml(msg.robot_name, out);
    out << ", ";
  }

  // member: config_version
  {
    out << "config_version: ";
    rosidl_generator_traits::value_to_yaml(msg.config_version, out);
    out << ", ";
  }

  // member: config_hash
  {
    out << "config_hash: ";
    rosidl_generator_traits::value_to_yaml(msg.config_hash, out);
    out << ", ";
  }

  // member: sources_verified
  {
    out << "sources_verified: ";
    rosidl_generator_traits::value_to_yaml(msg.sources_verified, out);
    out << ", ";
  }

  // member: warnings
  {
    if (msg.warnings.size() == 0) {
      out << "warnings: []";
    } else {
      out << "warnings: [";
      size_t pending_items = msg.warnings.size();
      for (auto item : msg.warnings) {
        rosidl_generator_traits::value_to_yaml(item, out);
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
  const ConfigInfo & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: loaded_at
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "loaded_at:\n";
    to_block_style_yaml(msg.loaded_at, out, indentation + 2);
  }

  // member: schema_version
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "schema_version: ";
    rosidl_generator_traits::value_to_yaml(msg.schema_version, out);
    out << "\n";
  }

  // member: model
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "model: ";
    rosidl_generator_traits::value_to_yaml(msg.model, out);
    out << "\n";
  }

  // member: robot_name
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "robot_name: ";
    rosidl_generator_traits::value_to_yaml(msg.robot_name, out);
    out << "\n";
  }

  // member: config_version
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "config_version: ";
    rosidl_generator_traits::value_to_yaml(msg.config_version, out);
    out << "\n";
  }

  // member: config_hash
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "config_hash: ";
    rosidl_generator_traits::value_to_yaml(msg.config_hash, out);
    out << "\n";
  }

  // member: sources_verified
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "sources_verified: ";
    rosidl_generator_traits::value_to_yaml(msg.sources_verified, out);
    out << "\n";
  }

  // member: warnings
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.warnings.size() == 0) {
      out << "warnings: []\n";
    } else {
      out << "warnings:\n";
      for (auto item : msg.warnings) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "- ";
        rosidl_generator_traits::value_to_yaml(item, out);
        out << "\n";
      }
    }
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const ConfigInfo & msg, bool use_flow_style = false)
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
  const agv_interfaces::msg::ConfigInfo & msg,
  std::ostream & out, size_t indentation = 0)
{
  agv_interfaces::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use agv_interfaces::msg::to_yaml() instead")]]
inline std::string to_yaml(const agv_interfaces::msg::ConfigInfo & msg)
{
  return agv_interfaces::msg::to_yaml(msg);
}

template<>
inline const char * data_type<agv_interfaces::msg::ConfigInfo>()
{
  return "agv_interfaces::msg::ConfigInfo";
}

template<>
inline const char * name<agv_interfaces::msg::ConfigInfo>()
{
  return "agv_interfaces/msg/ConfigInfo";
}

template<>
struct has_fixed_size<agv_interfaces::msg::ConfigInfo>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<agv_interfaces::msg::ConfigInfo>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<agv_interfaces::msg::ConfigInfo>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // AGV_INTERFACES__MSG__DETAIL__CONFIG_INFO__TRAITS_HPP_
