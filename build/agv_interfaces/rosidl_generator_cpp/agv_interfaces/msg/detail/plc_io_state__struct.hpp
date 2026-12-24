// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from agv_interfaces:msg/PlcIoState.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/plc_io_state.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__PLC_IO_STATE__STRUCT_HPP_
#define AGV_INTERFACES__MSG__DETAIL__PLC_IO_STATE__STRUCT_HPP_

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
# define DEPRECATED__agv_interfaces__msg__PlcIoState __attribute__((deprecated))
#else
# define DEPRECATED__agv_interfaces__msg__PlcIoState __declspec(deprecated)
#endif

namespace agv_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct PlcIoState_
{
  using Type = PlcIoState_<ContainerAllocator>;

  explicit PlcIoState_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->online = false;
      this->estop_hw = false;
      this->start_button = false;
      this->stop_button = false;
      this->bumper_left = false;
      this->bumper_right = false;
      this->cargo_present = false;
      this->tower_light_mask = 0;
      this->sensor_mask = 0;
      this->pio_in_mask = 0;
      this->pio_out_mask = 0;
    }
  }

  explicit PlcIoState_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->online = false;
      this->estop_hw = false;
      this->start_button = false;
      this->stop_button = false;
      this->bumper_left = false;
      this->bumper_right = false;
      this->cargo_present = false;
      this->tower_light_mask = 0;
      this->sensor_mask = 0;
      this->pio_in_mask = 0;
      this->pio_out_mask = 0;
    }
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _online_type =
    bool;
  _online_type online;
  using _estop_hw_type =
    bool;
  _estop_hw_type estop_hw;
  using _start_button_type =
    bool;
  _start_button_type start_button;
  using _stop_button_type =
    bool;
  _stop_button_type stop_button;
  using _bumper_left_type =
    bool;
  _bumper_left_type bumper_left;
  using _bumper_right_type =
    bool;
  _bumper_right_type bumper_right;
  using _cargo_present_type =
    bool;
  _cargo_present_type cargo_present;
  using _tower_light_mask_type =
    uint8_t;
  _tower_light_mask_type tower_light_mask;
  using _sensor_mask_type =
    uint16_t;
  _sensor_mask_type sensor_mask;
  using _pio_in_mask_type =
    uint8_t;
  _pio_in_mask_type pio_in_mask;
  using _pio_out_mask_type =
    uint8_t;
  _pio_out_mask_type pio_out_mask;

  // setters for named parameter idiom
  Type & set__header(
    const std_msgs::msg::Header_<ContainerAllocator> & _arg)
  {
    this->header = _arg;
    return *this;
  }
  Type & set__online(
    const bool & _arg)
  {
    this->online = _arg;
    return *this;
  }
  Type & set__estop_hw(
    const bool & _arg)
  {
    this->estop_hw = _arg;
    return *this;
  }
  Type & set__start_button(
    const bool & _arg)
  {
    this->start_button = _arg;
    return *this;
  }
  Type & set__stop_button(
    const bool & _arg)
  {
    this->stop_button = _arg;
    return *this;
  }
  Type & set__bumper_left(
    const bool & _arg)
  {
    this->bumper_left = _arg;
    return *this;
  }
  Type & set__bumper_right(
    const bool & _arg)
  {
    this->bumper_right = _arg;
    return *this;
  }
  Type & set__cargo_present(
    const bool & _arg)
  {
    this->cargo_present = _arg;
    return *this;
  }
  Type & set__tower_light_mask(
    const uint8_t & _arg)
  {
    this->tower_light_mask = _arg;
    return *this;
  }
  Type & set__sensor_mask(
    const uint16_t & _arg)
  {
    this->sensor_mask = _arg;
    return *this;
  }
  Type & set__pio_in_mask(
    const uint8_t & _arg)
  {
    this->pio_in_mask = _arg;
    return *this;
  }
  Type & set__pio_out_mask(
    const uint8_t & _arg)
  {
    this->pio_out_mask = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    agv_interfaces::msg::PlcIoState_<ContainerAllocator> *;
  using ConstRawPtr =
    const agv_interfaces::msg::PlcIoState_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<agv_interfaces::msg::PlcIoState_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<agv_interfaces::msg::PlcIoState_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      agv_interfaces::msg::PlcIoState_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<agv_interfaces::msg::PlcIoState_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      agv_interfaces::msg::PlcIoState_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<agv_interfaces::msg::PlcIoState_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<agv_interfaces::msg::PlcIoState_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<agv_interfaces::msg::PlcIoState_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__agv_interfaces__msg__PlcIoState
    std::shared_ptr<agv_interfaces::msg::PlcIoState_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__agv_interfaces__msg__PlcIoState
    std::shared_ptr<agv_interfaces::msg::PlcIoState_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const PlcIoState_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->online != other.online) {
      return false;
    }
    if (this->estop_hw != other.estop_hw) {
      return false;
    }
    if (this->start_button != other.start_button) {
      return false;
    }
    if (this->stop_button != other.stop_button) {
      return false;
    }
    if (this->bumper_left != other.bumper_left) {
      return false;
    }
    if (this->bumper_right != other.bumper_right) {
      return false;
    }
    if (this->cargo_present != other.cargo_present) {
      return false;
    }
    if (this->tower_light_mask != other.tower_light_mask) {
      return false;
    }
    if (this->sensor_mask != other.sensor_mask) {
      return false;
    }
    if (this->pio_in_mask != other.pio_in_mask) {
      return false;
    }
    if (this->pio_out_mask != other.pio_out_mask) {
      return false;
    }
    return true;
  }
  bool operator!=(const PlcIoState_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct PlcIoState_

// alias to use template instance with default allocator
using PlcIoState =
  agv_interfaces::msg::PlcIoState_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace agv_interfaces

#endif  // AGV_INTERFACES__MSG__DETAIL__PLC_IO_STATE__STRUCT_HPP_
