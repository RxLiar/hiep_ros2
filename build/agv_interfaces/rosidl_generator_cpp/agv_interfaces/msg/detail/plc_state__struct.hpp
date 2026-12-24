// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from agv_interfaces:msg/PlcState.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/plc_state.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__PLC_STATE__STRUCT_HPP_
#define AGV_INTERFACES__MSG__DETAIL__PLC_STATE__STRUCT_HPP_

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
# define DEPRECATED__agv_interfaces__msg__PlcState __attribute__((deprecated))
#else
# define DEPRECATED__agv_interfaces__msg__PlcState __declspec(deprecated)
#endif

namespace agv_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct PlcState_
{
  using Type = PlcState_<ContainerAllocator>;

  explicit PlcState_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->online = false;
      this->port = "";
      this->firmware = "";
      this->uptime_ms = 0ul;
      this->age_s = 0.0f;
      this->rtt_ms = 0.0f;
      this->rx_count = 0ul;
      this->tx_count = 0ul;
      this->crc_errors_host = 0ul;
      this->crc_errors_plc = 0ul;
      this->nack_count = 0ul;
      this->retry_count = 0ul;
      this->dropped_count = 0ul;
      this->estop = false;
      this->stop_button = false;
      this->start_button = false;
      this->bumper_left = false;
      this->bumper_right = false;
      this->charge_contact = false;
      this->relay_fault = false;
      this->horn = false;
      this->sensor_mask = 0;
      this->cargo_mask = 0;
      this->running_mask = 0;
      this->fault_mask = 0;
      std::fill<typename std::array<uint8_t, 4>::iterator, uint8_t>(this->conveyor_mode.begin(), this->conveyor_mode.end(), 0);
      this->tower_light_mask = 0;
      this->raw_valid = false;
      this->x_mask = 0ul;
      this->y_mask = 0ul;
    }
  }

  explicit PlcState_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init),
    port(_alloc),
    firmware(_alloc),
    conveyor_mode(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->online = false;
      this->port = "";
      this->firmware = "";
      this->uptime_ms = 0ul;
      this->age_s = 0.0f;
      this->rtt_ms = 0.0f;
      this->rx_count = 0ul;
      this->tx_count = 0ul;
      this->crc_errors_host = 0ul;
      this->crc_errors_plc = 0ul;
      this->nack_count = 0ul;
      this->retry_count = 0ul;
      this->dropped_count = 0ul;
      this->estop = false;
      this->stop_button = false;
      this->start_button = false;
      this->bumper_left = false;
      this->bumper_right = false;
      this->charge_contact = false;
      this->relay_fault = false;
      this->horn = false;
      this->sensor_mask = 0;
      this->cargo_mask = 0;
      this->running_mask = 0;
      this->fault_mask = 0;
      std::fill<typename std::array<uint8_t, 4>::iterator, uint8_t>(this->conveyor_mode.begin(), this->conveyor_mode.end(), 0);
      this->tower_light_mask = 0;
      this->raw_valid = false;
      this->x_mask = 0ul;
      this->y_mask = 0ul;
    }
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _online_type =
    bool;
  _online_type online;
  using _port_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _port_type port;
  using _firmware_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _firmware_type firmware;
  using _uptime_ms_type =
    uint32_t;
  _uptime_ms_type uptime_ms;
  using _age_s_type =
    float;
  _age_s_type age_s;
  using _rtt_ms_type =
    float;
  _rtt_ms_type rtt_ms;
  using _rx_count_type =
    uint32_t;
  _rx_count_type rx_count;
  using _tx_count_type =
    uint32_t;
  _tx_count_type tx_count;
  using _crc_errors_host_type =
    uint32_t;
  _crc_errors_host_type crc_errors_host;
  using _crc_errors_plc_type =
    uint32_t;
  _crc_errors_plc_type crc_errors_plc;
  using _nack_count_type =
    uint32_t;
  _nack_count_type nack_count;
  using _retry_count_type =
    uint32_t;
  _retry_count_type retry_count;
  using _dropped_count_type =
    uint32_t;
  _dropped_count_type dropped_count;
  using _estop_type =
    bool;
  _estop_type estop;
  using _stop_button_type =
    bool;
  _stop_button_type stop_button;
  using _start_button_type =
    bool;
  _start_button_type start_button;
  using _bumper_left_type =
    bool;
  _bumper_left_type bumper_left;
  using _bumper_right_type =
    bool;
  _bumper_right_type bumper_right;
  using _charge_contact_type =
    bool;
  _charge_contact_type charge_contact;
  using _relay_fault_type =
    bool;
  _relay_fault_type relay_fault;
  using _horn_type =
    bool;
  _horn_type horn;
  using _sensor_mask_type =
    uint8_t;
  _sensor_mask_type sensor_mask;
  using _cargo_mask_type =
    uint8_t;
  _cargo_mask_type cargo_mask;
  using _running_mask_type =
    uint8_t;
  _running_mask_type running_mask;
  using _fault_mask_type =
    uint8_t;
  _fault_mask_type fault_mask;
  using _conveyor_mode_type =
    std::array<uint8_t, 4>;
  _conveyor_mode_type conveyor_mode;
  using _tower_light_mask_type =
    uint8_t;
  _tower_light_mask_type tower_light_mask;
  using _raw_valid_type =
    bool;
  _raw_valid_type raw_valid;
  using _x_mask_type =
    uint32_t;
  _x_mask_type x_mask;
  using _y_mask_type =
    uint32_t;
  _y_mask_type y_mask;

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
  Type & set__port(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->port = _arg;
    return *this;
  }
  Type & set__firmware(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->firmware = _arg;
    return *this;
  }
  Type & set__uptime_ms(
    const uint32_t & _arg)
  {
    this->uptime_ms = _arg;
    return *this;
  }
  Type & set__age_s(
    const float & _arg)
  {
    this->age_s = _arg;
    return *this;
  }
  Type & set__rtt_ms(
    const float & _arg)
  {
    this->rtt_ms = _arg;
    return *this;
  }
  Type & set__rx_count(
    const uint32_t & _arg)
  {
    this->rx_count = _arg;
    return *this;
  }
  Type & set__tx_count(
    const uint32_t & _arg)
  {
    this->tx_count = _arg;
    return *this;
  }
  Type & set__crc_errors_host(
    const uint32_t & _arg)
  {
    this->crc_errors_host = _arg;
    return *this;
  }
  Type & set__crc_errors_plc(
    const uint32_t & _arg)
  {
    this->crc_errors_plc = _arg;
    return *this;
  }
  Type & set__nack_count(
    const uint32_t & _arg)
  {
    this->nack_count = _arg;
    return *this;
  }
  Type & set__retry_count(
    const uint32_t & _arg)
  {
    this->retry_count = _arg;
    return *this;
  }
  Type & set__dropped_count(
    const uint32_t & _arg)
  {
    this->dropped_count = _arg;
    return *this;
  }
  Type & set__estop(
    const bool & _arg)
  {
    this->estop = _arg;
    return *this;
  }
  Type & set__stop_button(
    const bool & _arg)
  {
    this->stop_button = _arg;
    return *this;
  }
  Type & set__start_button(
    const bool & _arg)
  {
    this->start_button = _arg;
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
  Type & set__charge_contact(
    const bool & _arg)
  {
    this->charge_contact = _arg;
    return *this;
  }
  Type & set__relay_fault(
    const bool & _arg)
  {
    this->relay_fault = _arg;
    return *this;
  }
  Type & set__horn(
    const bool & _arg)
  {
    this->horn = _arg;
    return *this;
  }
  Type & set__sensor_mask(
    const uint8_t & _arg)
  {
    this->sensor_mask = _arg;
    return *this;
  }
  Type & set__cargo_mask(
    const uint8_t & _arg)
  {
    this->cargo_mask = _arg;
    return *this;
  }
  Type & set__running_mask(
    const uint8_t & _arg)
  {
    this->running_mask = _arg;
    return *this;
  }
  Type & set__fault_mask(
    const uint8_t & _arg)
  {
    this->fault_mask = _arg;
    return *this;
  }
  Type & set__conveyor_mode(
    const std::array<uint8_t, 4> & _arg)
  {
    this->conveyor_mode = _arg;
    return *this;
  }
  Type & set__tower_light_mask(
    const uint8_t & _arg)
  {
    this->tower_light_mask = _arg;
    return *this;
  }
  Type & set__raw_valid(
    const bool & _arg)
  {
    this->raw_valid = _arg;
    return *this;
  }
  Type & set__x_mask(
    const uint32_t & _arg)
  {
    this->x_mask = _arg;
    return *this;
  }
  Type & set__y_mask(
    const uint32_t & _arg)
  {
    this->y_mask = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    agv_interfaces::msg::PlcState_<ContainerAllocator> *;
  using ConstRawPtr =
    const agv_interfaces::msg::PlcState_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<agv_interfaces::msg::PlcState_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<agv_interfaces::msg::PlcState_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      agv_interfaces::msg::PlcState_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<agv_interfaces::msg::PlcState_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      agv_interfaces::msg::PlcState_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<agv_interfaces::msg::PlcState_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<agv_interfaces::msg::PlcState_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<agv_interfaces::msg::PlcState_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__agv_interfaces__msg__PlcState
    std::shared_ptr<agv_interfaces::msg::PlcState_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__agv_interfaces__msg__PlcState
    std::shared_ptr<agv_interfaces::msg::PlcState_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const PlcState_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->online != other.online) {
      return false;
    }
    if (this->port != other.port) {
      return false;
    }
    if (this->firmware != other.firmware) {
      return false;
    }
    if (this->uptime_ms != other.uptime_ms) {
      return false;
    }
    if (this->age_s != other.age_s) {
      return false;
    }
    if (this->rtt_ms != other.rtt_ms) {
      return false;
    }
    if (this->rx_count != other.rx_count) {
      return false;
    }
    if (this->tx_count != other.tx_count) {
      return false;
    }
    if (this->crc_errors_host != other.crc_errors_host) {
      return false;
    }
    if (this->crc_errors_plc != other.crc_errors_plc) {
      return false;
    }
    if (this->nack_count != other.nack_count) {
      return false;
    }
    if (this->retry_count != other.retry_count) {
      return false;
    }
    if (this->dropped_count != other.dropped_count) {
      return false;
    }
    if (this->estop != other.estop) {
      return false;
    }
    if (this->stop_button != other.stop_button) {
      return false;
    }
    if (this->start_button != other.start_button) {
      return false;
    }
    if (this->bumper_left != other.bumper_left) {
      return false;
    }
    if (this->bumper_right != other.bumper_right) {
      return false;
    }
    if (this->charge_contact != other.charge_contact) {
      return false;
    }
    if (this->relay_fault != other.relay_fault) {
      return false;
    }
    if (this->horn != other.horn) {
      return false;
    }
    if (this->sensor_mask != other.sensor_mask) {
      return false;
    }
    if (this->cargo_mask != other.cargo_mask) {
      return false;
    }
    if (this->running_mask != other.running_mask) {
      return false;
    }
    if (this->fault_mask != other.fault_mask) {
      return false;
    }
    if (this->conveyor_mode != other.conveyor_mode) {
      return false;
    }
    if (this->tower_light_mask != other.tower_light_mask) {
      return false;
    }
    if (this->raw_valid != other.raw_valid) {
      return false;
    }
    if (this->x_mask != other.x_mask) {
      return false;
    }
    if (this->y_mask != other.y_mask) {
      return false;
    }
    return true;
  }
  bool operator!=(const PlcState_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct PlcState_

// alias to use template instance with default allocator
using PlcState =
  agv_interfaces::msg::PlcState_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace agv_interfaces

#endif  // AGV_INTERFACES__MSG__DETAIL__PLC_STATE__STRUCT_HPP_
