// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from agv_interfaces:msg/CommLink.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/comm_link.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__COMM_LINK__STRUCT_HPP_
#define AGV_INTERFACES__MSG__DETAIL__COMM_LINK__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


#ifndef _WIN32
# define DEPRECATED__agv_interfaces__msg__CommLink __attribute__((deprecated))
#else
# define DEPRECATED__agv_interfaces__msg__CommLink __declspec(deprecated)
#endif

namespace agv_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct CommLink_
{
  using Type = CommLink_<ContainerAllocator>;

  explicit CommLink_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->name = "";
      this->protocol = "";
      this->state = 0;
      this->last_rx_age_s = 0.0f;
      this->rx_count = 0ull;
      this->tx_count = 0ull;
      this->error_count = 0ull;
      this->latency_ms = 0.0f;
      this->last_error_code = "";
      this->detail = "";
    }
  }

  explicit CommLink_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : name(_alloc),
    protocol(_alloc),
    last_error_code(_alloc),
    detail(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->name = "";
      this->protocol = "";
      this->state = 0;
      this->last_rx_age_s = 0.0f;
      this->rx_count = 0ull;
      this->tx_count = 0ull;
      this->error_count = 0ull;
      this->latency_ms = 0.0f;
      this->last_error_code = "";
      this->detail = "";
    }
  }

  // field types and members
  using _name_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _name_type name;
  using _protocol_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _protocol_type protocol;
  using _state_type =
    uint8_t;
  _state_type state;
  using _last_rx_age_s_type =
    float;
  _last_rx_age_s_type last_rx_age_s;
  using _rx_count_type =
    uint64_t;
  _rx_count_type rx_count;
  using _tx_count_type =
    uint64_t;
  _tx_count_type tx_count;
  using _error_count_type =
    uint64_t;
  _error_count_type error_count;
  using _latency_ms_type =
    float;
  _latency_ms_type latency_ms;
  using _last_error_code_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _last_error_code_type last_error_code;
  using _detail_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _detail_type detail;

  // setters for named parameter idiom
  Type & set__name(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->name = _arg;
    return *this;
  }
  Type & set__protocol(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->protocol = _arg;
    return *this;
  }
  Type & set__state(
    const uint8_t & _arg)
  {
    this->state = _arg;
    return *this;
  }
  Type & set__last_rx_age_s(
    const float & _arg)
  {
    this->last_rx_age_s = _arg;
    return *this;
  }
  Type & set__rx_count(
    const uint64_t & _arg)
  {
    this->rx_count = _arg;
    return *this;
  }
  Type & set__tx_count(
    const uint64_t & _arg)
  {
    this->tx_count = _arg;
    return *this;
  }
  Type & set__error_count(
    const uint64_t & _arg)
  {
    this->error_count = _arg;
    return *this;
  }
  Type & set__latency_ms(
    const float & _arg)
  {
    this->latency_ms = _arg;
    return *this;
  }
  Type & set__last_error_code(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->last_error_code = _arg;
    return *this;
  }
  Type & set__detail(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->detail = _arg;
    return *this;
  }

  // constant declarations
  static constexpr uint8_t STATE_UNKNOWN =
    0u;
  static constexpr uint8_t STATE_CONNECTED =
    1u;
  static constexpr uint8_t STATE_DEGRADED =
    2u;
  static constexpr uint8_t STATE_DISCONNECTED =
    3u;

  // pointer types
  using RawPtr =
    agv_interfaces::msg::CommLink_<ContainerAllocator> *;
  using ConstRawPtr =
    const agv_interfaces::msg::CommLink_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<agv_interfaces::msg::CommLink_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<agv_interfaces::msg::CommLink_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      agv_interfaces::msg::CommLink_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<agv_interfaces::msg::CommLink_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      agv_interfaces::msg::CommLink_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<agv_interfaces::msg::CommLink_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<agv_interfaces::msg::CommLink_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<agv_interfaces::msg::CommLink_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__agv_interfaces__msg__CommLink
    std::shared_ptr<agv_interfaces::msg::CommLink_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__agv_interfaces__msg__CommLink
    std::shared_ptr<agv_interfaces::msg::CommLink_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const CommLink_ & other) const
  {
    if (this->name != other.name) {
      return false;
    }
    if (this->protocol != other.protocol) {
      return false;
    }
    if (this->state != other.state) {
      return false;
    }
    if (this->last_rx_age_s != other.last_rx_age_s) {
      return false;
    }
    if (this->rx_count != other.rx_count) {
      return false;
    }
    if (this->tx_count != other.tx_count) {
      return false;
    }
    if (this->error_count != other.error_count) {
      return false;
    }
    if (this->latency_ms != other.latency_ms) {
      return false;
    }
    if (this->last_error_code != other.last_error_code) {
      return false;
    }
    if (this->detail != other.detail) {
      return false;
    }
    return true;
  }
  bool operator!=(const CommLink_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct CommLink_

// alias to use template instance with default allocator
using CommLink =
  agv_interfaces::msg::CommLink_<std::allocator<void>>;

// constant definitions
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t CommLink_<ContainerAllocator>::STATE_UNKNOWN;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t CommLink_<ContainerAllocator>::STATE_CONNECTED;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t CommLink_<ContainerAllocator>::STATE_DEGRADED;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t CommLink_<ContainerAllocator>::STATE_DISCONNECTED;
#endif  // __cplusplus < 201703L

}  // namespace msg

}  // namespace agv_interfaces

#endif  // AGV_INTERFACES__MSG__DETAIL__COMM_LINK__STRUCT_HPP_
