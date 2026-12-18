// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from agv_interfaces:msg/ModeState.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/mode_state.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__MODE_STATE__STRUCT_HPP_
#define AGV_INTERFACES__MSG__DETAIL__MODE_STATE__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__agv_interfaces__msg__ModeState __attribute__((deprecated))
#else
# define DEPRECATED__agv_interfaces__msg__ModeState __declspec(deprecated)
#endif

namespace agv_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct ModeState_
{
  using Type = ModeState_<ContainerAllocator>;

  explicit ModeState_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->mode = 0;
      this->requested_mode = 0;
      this->transition_allowed = false;
      this->reason = "";
      this->dispatch_authority = 0;
      this->authority_owner = "";
    }
  }

  explicit ModeState_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init),
    reason(_alloc),
    authority_owner(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->mode = 0;
      this->requested_mode = 0;
      this->transition_allowed = false;
      this->reason = "";
      this->dispatch_authority = 0;
      this->authority_owner = "";
    }
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _mode_type =
    uint8_t;
  _mode_type mode;
  using _requested_mode_type =
    uint8_t;
  _requested_mode_type requested_mode;
  using _transition_allowed_type =
    bool;
  _transition_allowed_type transition_allowed;
  using _reason_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _reason_type reason;
  using _blocking_errors_type =
    std::vector<std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>>>;
  _blocking_errors_type blocking_errors;
  using _dispatch_authority_type =
    uint8_t;
  _dispatch_authority_type dispatch_authority;
  using _authority_owner_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _authority_owner_type authority_owner;

  // setters for named parameter idiom
  Type & set__header(
    const std_msgs::msg::Header_<ContainerAllocator> & _arg)
  {
    this->header = _arg;
    return *this;
  }
  Type & set__mode(
    const uint8_t & _arg)
  {
    this->mode = _arg;
    return *this;
  }
  Type & set__requested_mode(
    const uint8_t & _arg)
  {
    this->requested_mode = _arg;
    return *this;
  }
  Type & set__transition_allowed(
    const bool & _arg)
  {
    this->transition_allowed = _arg;
    return *this;
  }
  Type & set__reason(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->reason = _arg;
    return *this;
  }
  Type & set__blocking_errors(
    const std::vector<std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>>> & _arg)
  {
    this->blocking_errors = _arg;
    return *this;
  }
  Type & set__dispatch_authority(
    const uint8_t & _arg)
  {
    this->dispatch_authority = _arg;
    return *this;
  }
  Type & set__authority_owner(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->authority_owner = _arg;
    return *this;
  }

  // constant declarations
  static constexpr uint8_t MODE_AUTO =
    0u;
  static constexpr uint8_t MODE_MANUAL =
    1u;
  static constexpr uint8_t MODE_MAINTENANCE =
    2u;
  static constexpr uint8_t MODE_FAULT =
    3u;
  static constexpr uint8_t MODE_ESTOP =
    4u;
  static constexpr uint8_t AUTHORITY_NONE =
    0u;
  static constexpr uint8_t AUTHORITY_LOCAL_HMI =
    1u;
  static constexpr uint8_t AUTHORITY_ACS_AUTO =
    2u;

  // pointer types
  using RawPtr =
    agv_interfaces::msg::ModeState_<ContainerAllocator> *;
  using ConstRawPtr =
    const agv_interfaces::msg::ModeState_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<agv_interfaces::msg::ModeState_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<agv_interfaces::msg::ModeState_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      agv_interfaces::msg::ModeState_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<agv_interfaces::msg::ModeState_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      agv_interfaces::msg::ModeState_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<agv_interfaces::msg::ModeState_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<agv_interfaces::msg::ModeState_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<agv_interfaces::msg::ModeState_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__agv_interfaces__msg__ModeState
    std::shared_ptr<agv_interfaces::msg::ModeState_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__agv_interfaces__msg__ModeState
    std::shared_ptr<agv_interfaces::msg::ModeState_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const ModeState_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->mode != other.mode) {
      return false;
    }
    if (this->requested_mode != other.requested_mode) {
      return false;
    }
    if (this->transition_allowed != other.transition_allowed) {
      return false;
    }
    if (this->reason != other.reason) {
      return false;
    }
    if (this->blocking_errors != other.blocking_errors) {
      return false;
    }
    if (this->dispatch_authority != other.dispatch_authority) {
      return false;
    }
    if (this->authority_owner != other.authority_owner) {
      return false;
    }
    return true;
  }
  bool operator!=(const ModeState_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct ModeState_

// alias to use template instance with default allocator
using ModeState =
  agv_interfaces::msg::ModeState_<std::allocator<void>>;

// constant definitions
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t ModeState_<ContainerAllocator>::MODE_AUTO;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t ModeState_<ContainerAllocator>::MODE_MANUAL;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t ModeState_<ContainerAllocator>::MODE_MAINTENANCE;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t ModeState_<ContainerAllocator>::MODE_FAULT;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t ModeState_<ContainerAllocator>::MODE_ESTOP;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t ModeState_<ContainerAllocator>::AUTHORITY_NONE;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t ModeState_<ContainerAllocator>::AUTHORITY_LOCAL_HMI;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t ModeState_<ContainerAllocator>::AUTHORITY_ACS_AUTO;
#endif  // __cplusplus < 201703L

}  // namespace msg

}  // namespace agv_interfaces

#endif  // AGV_INTERFACES__MSG__DETAIL__MODE_STATE__STRUCT_HPP_
