// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from agv_interfaces:msg/PioState.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/pio_state.hpp"


#ifndef AGV_INTERFACES__MSG__DETAIL__PIO_STATE__STRUCT_HPP_
#define AGV_INTERFACES__MSG__DETAIL__PIO_STATE__STRUCT_HPP_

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
# define DEPRECATED__agv_interfaces__msg__PioState __attribute__((deprecated))
#else
# define DEPRECATED__agv_interfaces__msg__PioState __declspec(deprecated)
#endif

namespace agv_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct PioState_
{
  using Type = PioState_<ContainerAllocator>;

  explicit PioState_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->station_id = "";
      this->valid = false;
      this->es_ok = false;
      this->ho_avbl = false;
      this->l_req = false;
      this->u_req = false;
      this->ready = false;
      this->tr_req = false;
      this->busy = false;
      this->compt = false;
      this->detail = "";
    }
  }

  explicit PioState_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init),
    station_id(_alloc),
    detail(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->station_id = "";
      this->valid = false;
      this->es_ok = false;
      this->ho_avbl = false;
      this->l_req = false;
      this->u_req = false;
      this->ready = false;
      this->tr_req = false;
      this->busy = false;
      this->compt = false;
      this->detail = "";
    }
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _station_id_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _station_id_type station_id;
  using _valid_type =
    bool;
  _valid_type valid;
  using _es_ok_type =
    bool;
  _es_ok_type es_ok;
  using _ho_avbl_type =
    bool;
  _ho_avbl_type ho_avbl;
  using _l_req_type =
    bool;
  _l_req_type l_req;
  using _u_req_type =
    bool;
  _u_req_type u_req;
  using _ready_type =
    bool;
  _ready_type ready;
  using _tr_req_type =
    bool;
  _tr_req_type tr_req;
  using _busy_type =
    bool;
  _busy_type busy;
  using _compt_type =
    bool;
  _compt_type compt;
  using _detail_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _detail_type detail;

  // setters for named parameter idiom
  Type & set__header(
    const std_msgs::msg::Header_<ContainerAllocator> & _arg)
  {
    this->header = _arg;
    return *this;
  }
  Type & set__station_id(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->station_id = _arg;
    return *this;
  }
  Type & set__valid(
    const bool & _arg)
  {
    this->valid = _arg;
    return *this;
  }
  Type & set__es_ok(
    const bool & _arg)
  {
    this->es_ok = _arg;
    return *this;
  }
  Type & set__ho_avbl(
    const bool & _arg)
  {
    this->ho_avbl = _arg;
    return *this;
  }
  Type & set__l_req(
    const bool & _arg)
  {
    this->l_req = _arg;
    return *this;
  }
  Type & set__u_req(
    const bool & _arg)
  {
    this->u_req = _arg;
    return *this;
  }
  Type & set__ready(
    const bool & _arg)
  {
    this->ready = _arg;
    return *this;
  }
  Type & set__tr_req(
    const bool & _arg)
  {
    this->tr_req = _arg;
    return *this;
  }
  Type & set__busy(
    const bool & _arg)
  {
    this->busy = _arg;
    return *this;
  }
  Type & set__compt(
    const bool & _arg)
  {
    this->compt = _arg;
    return *this;
  }
  Type & set__detail(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->detail = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    agv_interfaces::msg::PioState_<ContainerAllocator> *;
  using ConstRawPtr =
    const agv_interfaces::msg::PioState_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<agv_interfaces::msg::PioState_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<agv_interfaces::msg::PioState_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      agv_interfaces::msg::PioState_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<agv_interfaces::msg::PioState_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      agv_interfaces::msg::PioState_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<agv_interfaces::msg::PioState_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<agv_interfaces::msg::PioState_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<agv_interfaces::msg::PioState_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__agv_interfaces__msg__PioState
    std::shared_ptr<agv_interfaces::msg::PioState_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__agv_interfaces__msg__PioState
    std::shared_ptr<agv_interfaces::msg::PioState_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const PioState_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->station_id != other.station_id) {
      return false;
    }
    if (this->valid != other.valid) {
      return false;
    }
    if (this->es_ok != other.es_ok) {
      return false;
    }
    if (this->ho_avbl != other.ho_avbl) {
      return false;
    }
    if (this->l_req != other.l_req) {
      return false;
    }
    if (this->u_req != other.u_req) {
      return false;
    }
    if (this->ready != other.ready) {
      return false;
    }
    if (this->tr_req != other.tr_req) {
      return false;
    }
    if (this->busy != other.busy) {
      return false;
    }
    if (this->compt != other.compt) {
      return false;
    }
    if (this->detail != other.detail) {
      return false;
    }
    return true;
  }
  bool operator!=(const PioState_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct PioState_

// alias to use template instance with default allocator
using PioState =
  agv_interfaces::msg::PioState_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace agv_interfaces

#endif  // AGV_INTERFACES__MSG__DETAIL__PIO_STATE__STRUCT_HPP_
