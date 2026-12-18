// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from agv_interfaces:msg/WheelCommand.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/wheel_command.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__WHEEL_COMMAND__STRUCT_HPP_
#define AGV_INTERFACES__MSG__DETAIL__WHEEL_COMMAND__STRUCT_HPP_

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
# define DEPRECATED__agv_interfaces__msg__WheelCommand __attribute__((deprecated))
#else
# define DEPRECATED__agv_interfaces__msg__WheelCommand __declspec(deprecated)
#endif

namespace agv_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct WheelCommand_
{
  using Type = WheelCommand_<ContainerAllocator>;

  explicit WheelCommand_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->left_rad_s = 0.0;
      this->right_rad_s = 0.0;
      this->enable = false;
    }
  }

  explicit WheelCommand_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->left_rad_s = 0.0;
      this->right_rad_s = 0.0;
      this->enable = false;
    }
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _left_rad_s_type =
    double;
  _left_rad_s_type left_rad_s;
  using _right_rad_s_type =
    double;
  _right_rad_s_type right_rad_s;
  using _enable_type =
    bool;
  _enable_type enable;

  // setters for named parameter idiom
  Type & set__header(
    const std_msgs::msg::Header_<ContainerAllocator> & _arg)
  {
    this->header = _arg;
    return *this;
  }
  Type & set__left_rad_s(
    const double & _arg)
  {
    this->left_rad_s = _arg;
    return *this;
  }
  Type & set__right_rad_s(
    const double & _arg)
  {
    this->right_rad_s = _arg;
    return *this;
  }
  Type & set__enable(
    const bool & _arg)
  {
    this->enable = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    agv_interfaces::msg::WheelCommand_<ContainerAllocator> *;
  using ConstRawPtr =
    const agv_interfaces::msg::WheelCommand_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<agv_interfaces::msg::WheelCommand_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<agv_interfaces::msg::WheelCommand_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      agv_interfaces::msg::WheelCommand_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<agv_interfaces::msg::WheelCommand_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      agv_interfaces::msg::WheelCommand_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<agv_interfaces::msg::WheelCommand_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<agv_interfaces::msg::WheelCommand_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<agv_interfaces::msg::WheelCommand_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__agv_interfaces__msg__WheelCommand
    std::shared_ptr<agv_interfaces::msg::WheelCommand_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__agv_interfaces__msg__WheelCommand
    std::shared_ptr<agv_interfaces::msg::WheelCommand_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const WheelCommand_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->left_rad_s != other.left_rad_s) {
      return false;
    }
    if (this->right_rad_s != other.right_rad_s) {
      return false;
    }
    if (this->enable != other.enable) {
      return false;
    }
    return true;
  }
  bool operator!=(const WheelCommand_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct WheelCommand_

// alias to use template instance with default allocator
using WheelCommand =
  agv_interfaces::msg::WheelCommand_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace agv_interfaces

#endif  // AGV_INTERFACES__MSG__DETAIL__WHEEL_COMMAND__STRUCT_HPP_
