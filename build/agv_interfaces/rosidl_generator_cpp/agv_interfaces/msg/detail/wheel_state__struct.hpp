// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from agv_interfaces:msg/WheelState.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/wheel_state.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__WHEEL_STATE__STRUCT_HPP_
#define AGV_INTERFACES__MSG__DETAIL__WHEEL_STATE__STRUCT_HPP_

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
# define DEPRECATED__agv_interfaces__msg__WheelState __attribute__((deprecated))
#else
# define DEPRECATED__agv_interfaces__msg__WheelState __declspec(deprecated)
#endif

namespace agv_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct WheelState_
{
  using Type = WheelState_<ContainerAllocator>;

  explicit WheelState_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->left_position_rad = 0.0;
      this->right_position_rad = 0.0;
      this->left_velocity_rad_s = 0.0;
      this->right_velocity_rad_s = 0.0;
      this->left_current_a = 0.0f;
      this->right_current_a = 0.0f;
      this->left_temperature_c = 0.0f;
      this->right_temperature_c = 0.0f;
      this->left_fault_code = 0;
      this->right_fault_code = 0;
      this->enabled = false;
    }
  }

  explicit WheelState_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->left_position_rad = 0.0;
      this->right_position_rad = 0.0;
      this->left_velocity_rad_s = 0.0;
      this->right_velocity_rad_s = 0.0;
      this->left_current_a = 0.0f;
      this->right_current_a = 0.0f;
      this->left_temperature_c = 0.0f;
      this->right_temperature_c = 0.0f;
      this->left_fault_code = 0;
      this->right_fault_code = 0;
      this->enabled = false;
    }
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _left_position_rad_type =
    double;
  _left_position_rad_type left_position_rad;
  using _right_position_rad_type =
    double;
  _right_position_rad_type right_position_rad;
  using _left_velocity_rad_s_type =
    double;
  _left_velocity_rad_s_type left_velocity_rad_s;
  using _right_velocity_rad_s_type =
    double;
  _right_velocity_rad_s_type right_velocity_rad_s;
  using _left_current_a_type =
    float;
  _left_current_a_type left_current_a;
  using _right_current_a_type =
    float;
  _right_current_a_type right_current_a;
  using _left_temperature_c_type =
    float;
  _left_temperature_c_type left_temperature_c;
  using _right_temperature_c_type =
    float;
  _right_temperature_c_type right_temperature_c;
  using _left_fault_code_type =
    uint16_t;
  _left_fault_code_type left_fault_code;
  using _right_fault_code_type =
    uint16_t;
  _right_fault_code_type right_fault_code;
  using _enabled_type =
    bool;
  _enabled_type enabled;

  // setters for named parameter idiom
  Type & set__header(
    const std_msgs::msg::Header_<ContainerAllocator> & _arg)
  {
    this->header = _arg;
    return *this;
  }
  Type & set__left_position_rad(
    const double & _arg)
  {
    this->left_position_rad = _arg;
    return *this;
  }
  Type & set__right_position_rad(
    const double & _arg)
  {
    this->right_position_rad = _arg;
    return *this;
  }
  Type & set__left_velocity_rad_s(
    const double & _arg)
  {
    this->left_velocity_rad_s = _arg;
    return *this;
  }
  Type & set__right_velocity_rad_s(
    const double & _arg)
  {
    this->right_velocity_rad_s = _arg;
    return *this;
  }
  Type & set__left_current_a(
    const float & _arg)
  {
    this->left_current_a = _arg;
    return *this;
  }
  Type & set__right_current_a(
    const float & _arg)
  {
    this->right_current_a = _arg;
    return *this;
  }
  Type & set__left_temperature_c(
    const float & _arg)
  {
    this->left_temperature_c = _arg;
    return *this;
  }
  Type & set__right_temperature_c(
    const float & _arg)
  {
    this->right_temperature_c = _arg;
    return *this;
  }
  Type & set__left_fault_code(
    const uint16_t & _arg)
  {
    this->left_fault_code = _arg;
    return *this;
  }
  Type & set__right_fault_code(
    const uint16_t & _arg)
  {
    this->right_fault_code = _arg;
    return *this;
  }
  Type & set__enabled(
    const bool & _arg)
  {
    this->enabled = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    agv_interfaces::msg::WheelState_<ContainerAllocator> *;
  using ConstRawPtr =
    const agv_interfaces::msg::WheelState_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<agv_interfaces::msg::WheelState_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<agv_interfaces::msg::WheelState_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      agv_interfaces::msg::WheelState_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<agv_interfaces::msg::WheelState_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      agv_interfaces::msg::WheelState_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<agv_interfaces::msg::WheelState_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<agv_interfaces::msg::WheelState_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<agv_interfaces::msg::WheelState_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__agv_interfaces__msg__WheelState
    std::shared_ptr<agv_interfaces::msg::WheelState_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__agv_interfaces__msg__WheelState
    std::shared_ptr<agv_interfaces::msg::WheelState_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const WheelState_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->left_position_rad != other.left_position_rad) {
      return false;
    }
    if (this->right_position_rad != other.right_position_rad) {
      return false;
    }
    if (this->left_velocity_rad_s != other.left_velocity_rad_s) {
      return false;
    }
    if (this->right_velocity_rad_s != other.right_velocity_rad_s) {
      return false;
    }
    if (this->left_current_a != other.left_current_a) {
      return false;
    }
    if (this->right_current_a != other.right_current_a) {
      return false;
    }
    if (this->left_temperature_c != other.left_temperature_c) {
      return false;
    }
    if (this->right_temperature_c != other.right_temperature_c) {
      return false;
    }
    if (this->left_fault_code != other.left_fault_code) {
      return false;
    }
    if (this->right_fault_code != other.right_fault_code) {
      return false;
    }
    if (this->enabled != other.enabled) {
      return false;
    }
    return true;
  }
  bool operator!=(const WheelState_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct WheelState_

// alias to use template instance with default allocator
using WheelState =
  agv_interfaces::msg::WheelState_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace agv_interfaces

#endif  // AGV_INTERFACES__MSG__DETAIL__WHEEL_STATE__STRUCT_HPP_
