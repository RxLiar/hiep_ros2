// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from agv_interfaces:msg/ErrorEvent.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/error_event.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__ERROR_EVENT__STRUCT_HPP_
#define AGV_INTERFACES__MSG__DETAIL__ERROR_EVENT__STRUCT_HPP_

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
# define DEPRECATED__agv_interfaces__msg__ErrorEvent __attribute__((deprecated))
#else
# define DEPRECATED__agv_interfaces__msg__ErrorEvent __declspec(deprecated)
#endif

namespace agv_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct ErrorEvent_
{
  using Type = ErrorEvent_<ContainerAllocator>;

  explicit ErrorEvent_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : stamp(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->code = "";
      this->error_class = 0;
      this->state = 0;
      this->blocks = 0;
      this->source = "";
      this->detail = "";
      this->trace_id = "";
      this->config_hash = "";
      this->occurrences = 0ul;
    }
  }

  explicit ErrorEvent_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : stamp(_alloc, _init),
    code(_alloc),
    source(_alloc),
    detail(_alloc),
    trace_id(_alloc),
    config_hash(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->code = "";
      this->error_class = 0;
      this->state = 0;
      this->blocks = 0;
      this->source = "";
      this->detail = "";
      this->trace_id = "";
      this->config_hash = "";
      this->occurrences = 0ul;
    }
  }

  // field types and members
  using _stamp_type =
    builtin_interfaces::msg::Time_<ContainerAllocator>;
  _stamp_type stamp;
  using _code_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _code_type code;
  using _error_class_type =
    uint8_t;
  _error_class_type error_class;
  using _state_type =
    uint8_t;
  _state_type state;
  using _blocks_type =
    uint8_t;
  _blocks_type blocks;
  using _source_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _source_type source;
  using _detail_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _detail_type detail;
  using _trace_id_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _trace_id_type trace_id;
  using _config_hash_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _config_hash_type config_hash;
  using _occurrences_type =
    uint32_t;
  _occurrences_type occurrences;

  // setters for named parameter idiom
  Type & set__stamp(
    const builtin_interfaces::msg::Time_<ContainerAllocator> & _arg)
  {
    this->stamp = _arg;
    return *this;
  }
  Type & set__code(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->code = _arg;
    return *this;
  }
  Type & set__error_class(
    const uint8_t & _arg)
  {
    this->error_class = _arg;
    return *this;
  }
  Type & set__state(
    const uint8_t & _arg)
  {
    this->state = _arg;
    return *this;
  }
  Type & set__blocks(
    const uint8_t & _arg)
  {
    this->blocks = _arg;
    return *this;
  }
  Type & set__source(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->source = _arg;
    return *this;
  }
  Type & set__detail(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->detail = _arg;
    return *this;
  }
  Type & set__trace_id(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->trace_id = _arg;
    return *this;
  }
  Type & set__config_hash(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->config_hash = _arg;
    return *this;
  }
  Type & set__occurrences(
    const uint32_t & _arg)
  {
    this->occurrences = _arg;
    return *this;
  }

  // constant declarations
  static constexpr uint8_t CLASS_WARNING =
    0u;
  static constexpr uint8_t CLASS_STOP =
    1u;
  static constexpr uint8_t CLASS_SAFETY =
    2u;
  static constexpr uint8_t STATE_RAISED =
    0u;
  static constexpr uint8_t STATE_CLEARED =
    1u;
  static constexpr uint8_t STATE_ACKNOWLEDGED =
    2u;
  static constexpr uint8_t STATE_WAITING_ACK =
    3u;
  static constexpr uint8_t BLOCKS_AUTO =
    1u;
  static constexpr uint8_t BLOCKS_MANUAL =
    2u;

  // pointer types
  using RawPtr =
    agv_interfaces::msg::ErrorEvent_<ContainerAllocator> *;
  using ConstRawPtr =
    const agv_interfaces::msg::ErrorEvent_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<agv_interfaces::msg::ErrorEvent_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<agv_interfaces::msg::ErrorEvent_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      agv_interfaces::msg::ErrorEvent_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<agv_interfaces::msg::ErrorEvent_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      agv_interfaces::msg::ErrorEvent_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<agv_interfaces::msg::ErrorEvent_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<agv_interfaces::msg::ErrorEvent_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<agv_interfaces::msg::ErrorEvent_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__agv_interfaces__msg__ErrorEvent
    std::shared_ptr<agv_interfaces::msg::ErrorEvent_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__agv_interfaces__msg__ErrorEvent
    std::shared_ptr<agv_interfaces::msg::ErrorEvent_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const ErrorEvent_ & other) const
  {
    if (this->stamp != other.stamp) {
      return false;
    }
    if (this->code != other.code) {
      return false;
    }
    if (this->error_class != other.error_class) {
      return false;
    }
    if (this->state != other.state) {
      return false;
    }
    if (this->blocks != other.blocks) {
      return false;
    }
    if (this->source != other.source) {
      return false;
    }
    if (this->detail != other.detail) {
      return false;
    }
    if (this->trace_id != other.trace_id) {
      return false;
    }
    if (this->config_hash != other.config_hash) {
      return false;
    }
    if (this->occurrences != other.occurrences) {
      return false;
    }
    return true;
  }
  bool operator!=(const ErrorEvent_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct ErrorEvent_

// alias to use template instance with default allocator
using ErrorEvent =
  agv_interfaces::msg::ErrorEvent_<std::allocator<void>>;

// constant definitions
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t ErrorEvent_<ContainerAllocator>::CLASS_WARNING;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t ErrorEvent_<ContainerAllocator>::CLASS_STOP;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t ErrorEvent_<ContainerAllocator>::CLASS_SAFETY;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t ErrorEvent_<ContainerAllocator>::STATE_RAISED;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t ErrorEvent_<ContainerAllocator>::STATE_CLEARED;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t ErrorEvent_<ContainerAllocator>::STATE_ACKNOWLEDGED;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t ErrorEvent_<ContainerAllocator>::STATE_WAITING_ACK;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t ErrorEvent_<ContainerAllocator>::BLOCKS_AUTO;
#endif  // __cplusplus < 201703L
#if __cplusplus < 201703L
// static constexpr member variable definitions are only needed in C++14 and below, deprecated in C++17
template<typename ContainerAllocator>
constexpr uint8_t ErrorEvent_<ContainerAllocator>::BLOCKS_MANUAL;
#endif  // __cplusplus < 201703L

}  // namespace msg

}  // namespace agv_interfaces

#endif  // AGV_INTERFACES__MSG__DETAIL__ERROR_EVENT__STRUCT_HPP_
