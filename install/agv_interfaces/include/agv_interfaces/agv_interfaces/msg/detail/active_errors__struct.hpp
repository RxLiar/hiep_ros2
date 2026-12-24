// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from agv_interfaces:msg/ActiveErrors.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/active_errors.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__ACTIVE_ERRORS__STRUCT_HPP_
#define AGV_INTERFACES__MSG__DETAIL__ACTIVE_ERRORS__STRUCT_HPP_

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
// Member 'errors'
#include "agv_interfaces/msg/detail/error_event__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__agv_interfaces__msg__ActiveErrors __attribute__((deprecated))
#else
# define DEPRECATED__agv_interfaces__msg__ActiveErrors __declspec(deprecated)
#endif

namespace agv_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct ActiveErrors_
{
  using Type = ActiveErrors_<ContainerAllocator>;

  explicit ActiveErrors_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init)
  {
    (void)_init;
  }

  explicit ActiveErrors_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init)
  {
    (void)_init;
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _errors_type =
    std::vector<agv_interfaces::msg::ErrorEvent_<ContainerAllocator>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<agv_interfaces::msg::ErrorEvent_<ContainerAllocator>>>;
  _errors_type errors;

  // setters for named parameter idiom
  Type & set__header(
    const std_msgs::msg::Header_<ContainerAllocator> & _arg)
  {
    this->header = _arg;
    return *this;
  }
  Type & set__errors(
    const std::vector<agv_interfaces::msg::ErrorEvent_<ContainerAllocator>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<agv_interfaces::msg::ErrorEvent_<ContainerAllocator>>> & _arg)
  {
    this->errors = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    agv_interfaces::msg::ActiveErrors_<ContainerAllocator> *;
  using ConstRawPtr =
    const agv_interfaces::msg::ActiveErrors_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<agv_interfaces::msg::ActiveErrors_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<agv_interfaces::msg::ActiveErrors_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      agv_interfaces::msg::ActiveErrors_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<agv_interfaces::msg::ActiveErrors_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      agv_interfaces::msg::ActiveErrors_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<agv_interfaces::msg::ActiveErrors_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<agv_interfaces::msg::ActiveErrors_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<agv_interfaces::msg::ActiveErrors_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__agv_interfaces__msg__ActiveErrors
    std::shared_ptr<agv_interfaces::msg::ActiveErrors_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__agv_interfaces__msg__ActiveErrors
    std::shared_ptr<agv_interfaces::msg::ActiveErrors_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const ActiveErrors_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->errors != other.errors) {
      return false;
    }
    return true;
  }
  bool operator!=(const ActiveErrors_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct ActiveErrors_

// alias to use template instance with default allocator
using ActiveErrors =
  agv_interfaces::msg::ActiveErrors_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace agv_interfaces

#endif  // AGV_INTERFACES__MSG__DETAIL__ACTIVE_ERRORS__STRUCT_HPP_
