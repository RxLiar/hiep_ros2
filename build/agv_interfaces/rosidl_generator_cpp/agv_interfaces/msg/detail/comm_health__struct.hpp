// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from agv_interfaces:msg/CommHealth.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/comm_health.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__COMM_HEALTH__STRUCT_HPP_
#define AGV_INTERFACES__MSG__DETAIL__COMM_HEALTH__STRUCT_HPP_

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
// Member 'links'
#include "agv_interfaces/msg/detail/comm_link__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__agv_interfaces__msg__CommHealth __attribute__((deprecated))
#else
# define DEPRECATED__agv_interfaces__msg__CommHealth __declspec(deprecated)
#endif

namespace agv_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct CommHealth_
{
  using Type = CommHealth_<ContainerAllocator>;

  explicit CommHealth_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init)
  {
    (void)_init;
  }

  explicit CommHealth_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init)
  {
    (void)_init;
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _links_type =
    std::vector<agv_interfaces::msg::CommLink_<ContainerAllocator>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<agv_interfaces::msg::CommLink_<ContainerAllocator>>>;
  _links_type links;

  // setters for named parameter idiom
  Type & set__header(
    const std_msgs::msg::Header_<ContainerAllocator> & _arg)
  {
    this->header = _arg;
    return *this;
  }
  Type & set__links(
    const std::vector<agv_interfaces::msg::CommLink_<ContainerAllocator>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<agv_interfaces::msg::CommLink_<ContainerAllocator>>> & _arg)
  {
    this->links = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    agv_interfaces::msg::CommHealth_<ContainerAllocator> *;
  using ConstRawPtr =
    const agv_interfaces::msg::CommHealth_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<agv_interfaces::msg::CommHealth_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<agv_interfaces::msg::CommHealth_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      agv_interfaces::msg::CommHealth_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<agv_interfaces::msg::CommHealth_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      agv_interfaces::msg::CommHealth_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<agv_interfaces::msg::CommHealth_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<agv_interfaces::msg::CommHealth_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<agv_interfaces::msg::CommHealth_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__agv_interfaces__msg__CommHealth
    std::shared_ptr<agv_interfaces::msg::CommHealth_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__agv_interfaces__msg__CommHealth
    std::shared_ptr<agv_interfaces::msg::CommHealth_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const CommHealth_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->links != other.links) {
      return false;
    }
    return true;
  }
  bool operator!=(const CommHealth_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct CommHealth_

// alias to use template instance with default allocator
using CommHealth =
  agv_interfaces::msg::CommHealth_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace agv_interfaces

#endif  // AGV_INTERFACES__MSG__DETAIL__COMM_HEALTH__STRUCT_HPP_
