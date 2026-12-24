// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from agv_interfaces:msg/ConfigInfo.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/config_info.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__CONFIG_INFO__STRUCT_HPP_
#define AGV_INTERFACES__MSG__DETAIL__CONFIG_INFO__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


// Include directives for member types
// Member 'loaded_at'
#include "builtin_interfaces/msg/detail/time__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__agv_interfaces__msg__ConfigInfo __attribute__((deprecated))
#else
# define DEPRECATED__agv_interfaces__msg__ConfigInfo __declspec(deprecated)
#endif

namespace agv_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct ConfigInfo_
{
  using Type = ConfigInfo_<ContainerAllocator>;

  explicit ConfigInfo_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : loaded_at(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->schema_version = "";
      this->model = "";
      this->robot_name = "";
      this->config_version = "";
      this->config_hash = "";
      this->sources_verified = false;
    }
  }

  explicit ConfigInfo_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : loaded_at(_alloc, _init),
    schema_version(_alloc),
    model(_alloc),
    robot_name(_alloc),
    config_version(_alloc),
    config_hash(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->schema_version = "";
      this->model = "";
      this->robot_name = "";
      this->config_version = "";
      this->config_hash = "";
      this->sources_verified = false;
    }
  }

  // field types and members
  using _loaded_at_type =
    builtin_interfaces::msg::Time_<ContainerAllocator>;
  _loaded_at_type loaded_at;
  using _schema_version_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _schema_version_type schema_version;
  using _model_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _model_type model;
  using _robot_name_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _robot_name_type robot_name;
  using _config_version_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _config_version_type config_version;
  using _config_hash_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _config_hash_type config_hash;
  using _sources_verified_type =
    bool;
  _sources_verified_type sources_verified;
  using _warnings_type =
    std::vector<std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>>>;
  _warnings_type warnings;

  // setters for named parameter idiom
  Type & set__loaded_at(
    const builtin_interfaces::msg::Time_<ContainerAllocator> & _arg)
  {
    this->loaded_at = _arg;
    return *this;
  }
  Type & set__schema_version(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->schema_version = _arg;
    return *this;
  }
  Type & set__model(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->model = _arg;
    return *this;
  }
  Type & set__robot_name(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->robot_name = _arg;
    return *this;
  }
  Type & set__config_version(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->config_version = _arg;
    return *this;
  }
  Type & set__config_hash(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->config_hash = _arg;
    return *this;
  }
  Type & set__sources_verified(
    const bool & _arg)
  {
    this->sources_verified = _arg;
    return *this;
  }
  Type & set__warnings(
    const std::vector<std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>>> & _arg)
  {
    this->warnings = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    agv_interfaces::msg::ConfigInfo_<ContainerAllocator> *;
  using ConstRawPtr =
    const agv_interfaces::msg::ConfigInfo_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<agv_interfaces::msg::ConfigInfo_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<agv_interfaces::msg::ConfigInfo_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      agv_interfaces::msg::ConfigInfo_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<agv_interfaces::msg::ConfigInfo_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      agv_interfaces::msg::ConfigInfo_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<agv_interfaces::msg::ConfigInfo_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<agv_interfaces::msg::ConfigInfo_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<agv_interfaces::msg::ConfigInfo_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__agv_interfaces__msg__ConfigInfo
    std::shared_ptr<agv_interfaces::msg::ConfigInfo_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__agv_interfaces__msg__ConfigInfo
    std::shared_ptr<agv_interfaces::msg::ConfigInfo_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const ConfigInfo_ & other) const
  {
    if (this->loaded_at != other.loaded_at) {
      return false;
    }
    if (this->schema_version != other.schema_version) {
      return false;
    }
    if (this->model != other.model) {
      return false;
    }
    if (this->robot_name != other.robot_name) {
      return false;
    }
    if (this->config_version != other.config_version) {
      return false;
    }
    if (this->config_hash != other.config_hash) {
      return false;
    }
    if (this->sources_verified != other.sources_verified) {
      return false;
    }
    if (this->warnings != other.warnings) {
      return false;
    }
    return true;
  }
  bool operator!=(const ConfigInfo_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct ConfigInfo_

// alias to use template instance with default allocator
using ConfigInfo =
  agv_interfaces::msg::ConfigInfo_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace agv_interfaces

#endif  // AGV_INTERFACES__MSG__DETAIL__CONFIG_INFO__STRUCT_HPP_
