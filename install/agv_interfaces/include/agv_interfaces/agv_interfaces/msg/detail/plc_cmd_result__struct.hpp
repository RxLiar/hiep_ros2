// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from agv_interfaces:msg/PlcCmdResult.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/plc_cmd_result.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__PLC_CMD_RESULT__STRUCT_HPP_
#define AGV_INTERFACES__MSG__DETAIL__PLC_CMD_RESULT__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


// Include directives for member types
// Member 'stamp'
#include "builtin_interfaces/msg/detail/time__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__agv_interfaces__msg__PlcCmdResult __attribute__((deprecated))
#else
# define DEPRECATED__agv_interfaces__msg__PlcCmdResult __declspec(deprecated)
#endif

namespace agv_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct PlcCmdResult_
{
  using Type = PlcCmdResult_<ContainerAllocator>;

  explicit PlcCmdResult_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : stamp(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->command = "";
      this->description = "";
      this->ok = false;
      this->reason = "";
      this->latency_ms = 0.0f;
    }
  }

  explicit PlcCmdResult_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : stamp(_alloc, _init),
    command(_alloc),
    description(_alloc),
    reason(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->command = "";
      this->description = "";
      this->ok = false;
      this->reason = "";
      this->latency_ms = 0.0f;
    }
  }

  // field types and members
  using _stamp_type =
    builtin_interfaces::msg::Time_<ContainerAllocator>;
  _stamp_type stamp;
  using _command_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _command_type command;
  using _description_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _description_type description;
  using _ok_type =
    bool;
  _ok_type ok;
  using _reason_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _reason_type reason;
  using _latency_ms_type =
    float;
  _latency_ms_type latency_ms;

  // setters for named parameter idiom
  Type & set__stamp(
    const builtin_interfaces::msg::Time_<ContainerAllocator> & _arg)
  {
    this->stamp = _arg;
    return *this;
  }
  Type & set__command(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->command = _arg;
    return *this;
  }
  Type & set__description(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->description = _arg;
    return *this;
  }
  Type & set__ok(
    const bool & _arg)
  {
    this->ok = _arg;
    return *this;
  }
  Type & set__reason(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->reason = _arg;
    return *this;
  }
  Type & set__latency_ms(
    const float & _arg)
  {
    this->latency_ms = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    agv_interfaces::msg::PlcCmdResult_<ContainerAllocator> *;
  using ConstRawPtr =
    const agv_interfaces::msg::PlcCmdResult_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<agv_interfaces::msg::PlcCmdResult_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<agv_interfaces::msg::PlcCmdResult_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      agv_interfaces::msg::PlcCmdResult_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<agv_interfaces::msg::PlcCmdResult_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      agv_interfaces::msg::PlcCmdResult_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<agv_interfaces::msg::PlcCmdResult_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<agv_interfaces::msg::PlcCmdResult_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<agv_interfaces::msg::PlcCmdResult_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__agv_interfaces__msg__PlcCmdResult
    std::shared_ptr<agv_interfaces::msg::PlcCmdResult_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__agv_interfaces__msg__PlcCmdResult
    std::shared_ptr<agv_interfaces::msg::PlcCmdResult_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const PlcCmdResult_ & other) const
  {
    if (this->stamp != other.stamp) {
      return false;
    }
    if (this->command != other.command) {
      return false;
    }
    if (this->description != other.description) {
      return false;
    }
    if (this->ok != other.ok) {
      return false;
    }
    if (this->reason != other.reason) {
      return false;
    }
    if (this->latency_ms != other.latency_ms) {
      return false;
    }
    return true;
  }
  bool operator!=(const PlcCmdResult_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct PlcCmdResult_

// alias to use template instance with default allocator
using PlcCmdResult =
  agv_interfaces::msg::PlcCmdResult_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace agv_interfaces

#endif  // AGV_INTERFACES__MSG__DETAIL__PLC_CMD_RESULT__STRUCT_HPP_
