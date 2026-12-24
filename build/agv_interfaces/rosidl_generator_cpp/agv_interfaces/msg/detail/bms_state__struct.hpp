// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from agv_interfaces:msg/BmsState.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/bms_state.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__BMS_STATE__STRUCT_HPP_
#define AGV_INTERFACES__MSG__DETAIL__BMS_STATE__STRUCT_HPP_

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
# define DEPRECATED__agv_interfaces__msg__BmsState __attribute__((deprecated))
#else
# define DEPRECATED__agv_interfaces__msg__BmsState __declspec(deprecated)
#endif

namespace agv_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct BmsState_
{
  using Type = BmsState_<ContainerAllocator>;

  explicit BmsState_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->online = false;
      this->transport = "";
      this->detail = "";
      this->age_s = 0.0f;
      this->rx_count = 0ul;
      this->tx_count = 0ul;
      this->error_count = 0ul;
      this->voltage_v = 0.0f;
      this->current_a = 0.0f;
      this->temperature_c = 0.0f;
      this->soc_pct = 0;
      this->soh_pct = 0;
      this->remaining_ah = 0.0f;
      this->remaining_wh = 0.0f;
      this->time_to_full_min = 0l;
      this->time_to_empty_min = 0l;
      this->cycles = 0l;
      this->charging = false;
      this->status_bits = 0;
      this->part_number = "";
      this->cells = 0;
      this->fw_version = 0;
    }
  }

  explicit BmsState_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init),
    transport(_alloc),
    detail(_alloc),
    part_number(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->online = false;
      this->transport = "";
      this->detail = "";
      this->age_s = 0.0f;
      this->rx_count = 0ul;
      this->tx_count = 0ul;
      this->error_count = 0ul;
      this->voltage_v = 0.0f;
      this->current_a = 0.0f;
      this->temperature_c = 0.0f;
      this->soc_pct = 0;
      this->soh_pct = 0;
      this->remaining_ah = 0.0f;
      this->remaining_wh = 0.0f;
      this->time_to_full_min = 0l;
      this->time_to_empty_min = 0l;
      this->cycles = 0l;
      this->charging = false;
      this->status_bits = 0;
      this->part_number = "";
      this->cells = 0;
      this->fw_version = 0;
    }
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _online_type =
    bool;
  _online_type online;
  using _transport_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _transport_type transport;
  using _detail_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _detail_type detail;
  using _age_s_type =
    float;
  _age_s_type age_s;
  using _rx_count_type =
    uint32_t;
  _rx_count_type rx_count;
  using _tx_count_type =
    uint32_t;
  _tx_count_type tx_count;
  using _error_count_type =
    uint32_t;
  _error_count_type error_count;
  using _voltage_v_type =
    float;
  _voltage_v_type voltage_v;
  using _current_a_type =
    float;
  _current_a_type current_a;
  using _temperature_c_type =
    float;
  _temperature_c_type temperature_c;
  using _soc_pct_type =
    int16_t;
  _soc_pct_type soc_pct;
  using _soh_pct_type =
    int16_t;
  _soh_pct_type soh_pct;
  using _remaining_ah_type =
    float;
  _remaining_ah_type remaining_ah;
  using _remaining_wh_type =
    float;
  _remaining_wh_type remaining_wh;
  using _time_to_full_min_type =
    int32_t;
  _time_to_full_min_type time_to_full_min;
  using _time_to_empty_min_type =
    int32_t;
  _time_to_empty_min_type time_to_empty_min;
  using _cycles_type =
    int32_t;
  _cycles_type cycles;
  using _charging_type =
    bool;
  _charging_type charging;
  using _status_bits_type =
    uint16_t;
  _status_bits_type status_bits;
  using _part_number_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _part_number_type part_number;
  using _cells_type =
    int16_t;
  _cells_type cells;
  using _fw_version_type =
    int16_t;
  _fw_version_type fw_version;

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
  Type & set__transport(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->transport = _arg;
    return *this;
  }
  Type & set__detail(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->detail = _arg;
    return *this;
  }
  Type & set__age_s(
    const float & _arg)
  {
    this->age_s = _arg;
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
  Type & set__error_count(
    const uint32_t & _arg)
  {
    this->error_count = _arg;
    return *this;
  }
  Type & set__voltage_v(
    const float & _arg)
  {
    this->voltage_v = _arg;
    return *this;
  }
  Type & set__current_a(
    const float & _arg)
  {
    this->current_a = _arg;
    return *this;
  }
  Type & set__temperature_c(
    const float & _arg)
  {
    this->temperature_c = _arg;
    return *this;
  }
  Type & set__soc_pct(
    const int16_t & _arg)
  {
    this->soc_pct = _arg;
    return *this;
  }
  Type & set__soh_pct(
    const int16_t & _arg)
  {
    this->soh_pct = _arg;
    return *this;
  }
  Type & set__remaining_ah(
    const float & _arg)
  {
    this->remaining_ah = _arg;
    return *this;
  }
  Type & set__remaining_wh(
    const float & _arg)
  {
    this->remaining_wh = _arg;
    return *this;
  }
  Type & set__time_to_full_min(
    const int32_t & _arg)
  {
    this->time_to_full_min = _arg;
    return *this;
  }
  Type & set__time_to_empty_min(
    const int32_t & _arg)
  {
    this->time_to_empty_min = _arg;
    return *this;
  }
  Type & set__cycles(
    const int32_t & _arg)
  {
    this->cycles = _arg;
    return *this;
  }
  Type & set__charging(
    const bool & _arg)
  {
    this->charging = _arg;
    return *this;
  }
  Type & set__status_bits(
    const uint16_t & _arg)
  {
    this->status_bits = _arg;
    return *this;
  }
  Type & set__part_number(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->part_number = _arg;
    return *this;
  }
  Type & set__cells(
    const int16_t & _arg)
  {
    this->cells = _arg;
    return *this;
  }
  Type & set__fw_version(
    const int16_t & _arg)
  {
    this->fw_version = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    agv_interfaces::msg::BmsState_<ContainerAllocator> *;
  using ConstRawPtr =
    const agv_interfaces::msg::BmsState_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<agv_interfaces::msg::BmsState_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<agv_interfaces::msg::BmsState_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      agv_interfaces::msg::BmsState_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<agv_interfaces::msg::BmsState_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      agv_interfaces::msg::BmsState_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<agv_interfaces::msg::BmsState_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<agv_interfaces::msg::BmsState_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<agv_interfaces::msg::BmsState_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__agv_interfaces__msg__BmsState
    std::shared_ptr<agv_interfaces::msg::BmsState_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__agv_interfaces__msg__BmsState
    std::shared_ptr<agv_interfaces::msg::BmsState_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const BmsState_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->online != other.online) {
      return false;
    }
    if (this->transport != other.transport) {
      return false;
    }
    if (this->detail != other.detail) {
      return false;
    }
    if (this->age_s != other.age_s) {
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
    if (this->voltage_v != other.voltage_v) {
      return false;
    }
    if (this->current_a != other.current_a) {
      return false;
    }
    if (this->temperature_c != other.temperature_c) {
      return false;
    }
    if (this->soc_pct != other.soc_pct) {
      return false;
    }
    if (this->soh_pct != other.soh_pct) {
      return false;
    }
    if (this->remaining_ah != other.remaining_ah) {
      return false;
    }
    if (this->remaining_wh != other.remaining_wh) {
      return false;
    }
    if (this->time_to_full_min != other.time_to_full_min) {
      return false;
    }
    if (this->time_to_empty_min != other.time_to_empty_min) {
      return false;
    }
    if (this->cycles != other.cycles) {
      return false;
    }
    if (this->charging != other.charging) {
      return false;
    }
    if (this->status_bits != other.status_bits) {
      return false;
    }
    if (this->part_number != other.part_number) {
      return false;
    }
    if (this->cells != other.cells) {
      return false;
    }
    if (this->fw_version != other.fw_version) {
      return false;
    }
    return true;
  }
  bool operator!=(const BmsState_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct BmsState_

// alias to use template instance with default allocator
using BmsState =
  agv_interfaces::msg::BmsState_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace agv_interfaces

#endif  // AGV_INTERFACES__MSG__DETAIL__BMS_STATE__STRUCT_HPP_
