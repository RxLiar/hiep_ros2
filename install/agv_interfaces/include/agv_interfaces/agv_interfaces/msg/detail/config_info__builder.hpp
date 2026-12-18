// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from agv_interfaces:msg/ConfigInfo.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/config_info.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__CONFIG_INFO__BUILDER_HPP_
#define AGV_INTERFACES__MSG__DETAIL__CONFIG_INFO__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "agv_interfaces/msg/detail/config_info__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace agv_interfaces
{

namespace msg
{

namespace builder
{

class Init_ConfigInfo_warnings
{
public:
  explicit Init_ConfigInfo_warnings(::agv_interfaces::msg::ConfigInfo & msg)
  : msg_(msg)
  {}
  ::agv_interfaces::msg::ConfigInfo warnings(::agv_interfaces::msg::ConfigInfo::_warnings_type arg)
  {
    msg_.warnings = std::move(arg);
    return std::move(msg_);
  }

private:
  ::agv_interfaces::msg::ConfigInfo msg_;
};

class Init_ConfigInfo_sources_verified
{
public:
  explicit Init_ConfigInfo_sources_verified(::agv_interfaces::msg::ConfigInfo & msg)
  : msg_(msg)
  {}
  Init_ConfigInfo_warnings sources_verified(::agv_interfaces::msg::ConfigInfo::_sources_verified_type arg)
  {
    msg_.sources_verified = std::move(arg);
    return Init_ConfigInfo_warnings(msg_);
  }

private:
  ::agv_interfaces::msg::ConfigInfo msg_;
};

class Init_ConfigInfo_config_hash
{
public:
  explicit Init_ConfigInfo_config_hash(::agv_interfaces::msg::ConfigInfo & msg)
  : msg_(msg)
  {}
  Init_ConfigInfo_sources_verified config_hash(::agv_interfaces::msg::ConfigInfo::_config_hash_type arg)
  {
    msg_.config_hash = std::move(arg);
    return Init_ConfigInfo_sources_verified(msg_);
  }

private:
  ::agv_interfaces::msg::ConfigInfo msg_;
};

class Init_ConfigInfo_config_version
{
public:
  explicit Init_ConfigInfo_config_version(::agv_interfaces::msg::ConfigInfo & msg)
  : msg_(msg)
  {}
  Init_ConfigInfo_config_hash config_version(::agv_interfaces::msg::ConfigInfo::_config_version_type arg)
  {
    msg_.config_version = std::move(arg);
    return Init_ConfigInfo_config_hash(msg_);
  }

private:
  ::agv_interfaces::msg::ConfigInfo msg_;
};

class Init_ConfigInfo_robot_name
{
public:
  explicit Init_ConfigInfo_robot_name(::agv_interfaces::msg::ConfigInfo & msg)
  : msg_(msg)
  {}
  Init_ConfigInfo_config_version robot_name(::agv_interfaces::msg::ConfigInfo::_robot_name_type arg)
  {
    msg_.robot_name = std::move(arg);
    return Init_ConfigInfo_config_version(msg_);
  }

private:
  ::agv_interfaces::msg::ConfigInfo msg_;
};

class Init_ConfigInfo_model
{
public:
  explicit Init_ConfigInfo_model(::agv_interfaces::msg::ConfigInfo & msg)
  : msg_(msg)
  {}
  Init_ConfigInfo_robot_name model(::agv_interfaces::msg::ConfigInfo::_model_type arg)
  {
    msg_.model = std::move(arg);
    return Init_ConfigInfo_robot_name(msg_);
  }

private:
  ::agv_interfaces::msg::ConfigInfo msg_;
};

class Init_ConfigInfo_schema_version
{
public:
  explicit Init_ConfigInfo_schema_version(::agv_interfaces::msg::ConfigInfo & msg)
  : msg_(msg)
  {}
  Init_ConfigInfo_model schema_version(::agv_interfaces::msg::ConfigInfo::_schema_version_type arg)
  {
    msg_.schema_version = std::move(arg);
    return Init_ConfigInfo_model(msg_);
  }

private:
  ::agv_interfaces::msg::ConfigInfo msg_;
};

class Init_ConfigInfo_loaded_at
{
public:
  Init_ConfigInfo_loaded_at()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_ConfigInfo_schema_version loaded_at(::agv_interfaces::msg::ConfigInfo::_loaded_at_type arg)
  {
    msg_.loaded_at = std::move(arg);
    return Init_ConfigInfo_schema_version(msg_);
  }

private:
  ::agv_interfaces::msg::ConfigInfo msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::agv_interfaces::msg::ConfigInfo>()
{
  return agv_interfaces::msg::builder::Init_ConfigInfo_loaded_at();
}

}  // namespace agv_interfaces

#endif  // AGV_INTERFACES__MSG__DETAIL__CONFIG_INFO__BUILDER_HPP_
