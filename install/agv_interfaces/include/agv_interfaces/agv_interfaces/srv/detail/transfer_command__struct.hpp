// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from agv_interfaces:srv/TransferCommand.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/srv/transfer_command.hpp"


#ifndef AGV_INTERFACES__SRV__DETAIL__TRANSFER_COMMAND__STRUCT_HPP_
#define AGV_INTERFACES__SRV__DETAIL__TRANSFER_COMMAND__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


#ifndef _WIN32
# define DEPRECATED__agv_interfaces__srv__TransferCommand_Request __attribute__((deprecated))
#else
# define DEPRECATED__agv_interfaces__srv__TransferCommand_Request __declspec(deprecated)
#endif

namespace agv_interfaces
{

namespace srv
{

// message struct
template<class ContainerAllocator>
struct TransferCommand_Request_
{
  using Type = TransferCommand_Request_<ContainerAllocator>;

  explicit TransferCommand_Request_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->order_id = "";
      this->station_id = "";
      this->action = "";
      this->pallet_id = "";
      this->timeout_s = 0.0f;
    }
  }

  explicit TransferCommand_Request_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : order_id(_alloc),
    station_id(_alloc),
    action(_alloc),
    pallet_id(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->order_id = "";
      this->station_id = "";
      this->action = "";
      this->pallet_id = "";
      this->timeout_s = 0.0f;
    }
  }

  // field types and members
  using _order_id_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _order_id_type order_id;
  using _station_id_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _station_id_type station_id;
  using _action_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _action_type action;
  using _pallet_id_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _pallet_id_type pallet_id;
  using _timeout_s_type =
    float;
  _timeout_s_type timeout_s;

  // setters for named parameter idiom
  Type & set__order_id(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->order_id = _arg;
    return *this;
  }
  Type & set__station_id(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->station_id = _arg;
    return *this;
  }
  Type & set__action(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->action = _arg;
    return *this;
  }
  Type & set__pallet_id(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->pallet_id = _arg;
    return *this;
  }
  Type & set__timeout_s(
    const float & _arg)
  {
    this->timeout_s = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    agv_interfaces::srv::TransferCommand_Request_<ContainerAllocator> *;
  using ConstRawPtr =
    const agv_interfaces::srv::TransferCommand_Request_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<agv_interfaces::srv::TransferCommand_Request_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<agv_interfaces::srv::TransferCommand_Request_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      agv_interfaces::srv::TransferCommand_Request_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<agv_interfaces::srv::TransferCommand_Request_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      agv_interfaces::srv::TransferCommand_Request_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<agv_interfaces::srv::TransferCommand_Request_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<agv_interfaces::srv::TransferCommand_Request_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<agv_interfaces::srv::TransferCommand_Request_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__agv_interfaces__srv__TransferCommand_Request
    std::shared_ptr<agv_interfaces::srv::TransferCommand_Request_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__agv_interfaces__srv__TransferCommand_Request
    std::shared_ptr<agv_interfaces::srv::TransferCommand_Request_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const TransferCommand_Request_ & other) const
  {
    if (this->order_id != other.order_id) {
      return false;
    }
    if (this->station_id != other.station_id) {
      return false;
    }
    if (this->action != other.action) {
      return false;
    }
    if (this->pallet_id != other.pallet_id) {
      return false;
    }
    if (this->timeout_s != other.timeout_s) {
      return false;
    }
    return true;
  }
  bool operator!=(const TransferCommand_Request_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct TransferCommand_Request_

// alias to use template instance with default allocator
using TransferCommand_Request =
  agv_interfaces::srv::TransferCommand_Request_<std::allocator<void>>;

// constant definitions

}  // namespace srv

}  // namespace agv_interfaces


#ifndef _WIN32
# define DEPRECATED__agv_interfaces__srv__TransferCommand_Response __attribute__((deprecated))
#else
# define DEPRECATED__agv_interfaces__srv__TransferCommand_Response __declspec(deprecated)
#endif

namespace agv_interfaces
{

namespace srv
{

// message struct
template<class ContainerAllocator>
struct TransferCommand_Response_
{
  using Type = TransferCommand_Response_<ContainerAllocator>;

  explicit TransferCommand_Response_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->accepted = false;
      this->reason = "";
    }
  }

  explicit TransferCommand_Response_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : reason(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->accepted = false;
      this->reason = "";
    }
  }

  // field types and members
  using _accepted_type =
    bool;
  _accepted_type accepted;
  using _reason_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _reason_type reason;

  // setters for named parameter idiom
  Type & set__accepted(
    const bool & _arg)
  {
    this->accepted = _arg;
    return *this;
  }
  Type & set__reason(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->reason = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    agv_interfaces::srv::TransferCommand_Response_<ContainerAllocator> *;
  using ConstRawPtr =
    const agv_interfaces::srv::TransferCommand_Response_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<agv_interfaces::srv::TransferCommand_Response_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<agv_interfaces::srv::TransferCommand_Response_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      agv_interfaces::srv::TransferCommand_Response_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<agv_interfaces::srv::TransferCommand_Response_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      agv_interfaces::srv::TransferCommand_Response_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<agv_interfaces::srv::TransferCommand_Response_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<agv_interfaces::srv::TransferCommand_Response_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<agv_interfaces::srv::TransferCommand_Response_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__agv_interfaces__srv__TransferCommand_Response
    std::shared_ptr<agv_interfaces::srv::TransferCommand_Response_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__agv_interfaces__srv__TransferCommand_Response
    std::shared_ptr<agv_interfaces::srv::TransferCommand_Response_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const TransferCommand_Response_ & other) const
  {
    if (this->accepted != other.accepted) {
      return false;
    }
    if (this->reason != other.reason) {
      return false;
    }
    return true;
  }
  bool operator!=(const TransferCommand_Response_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct TransferCommand_Response_

// alias to use template instance with default allocator
using TransferCommand_Response =
  agv_interfaces::srv::TransferCommand_Response_<std::allocator<void>>;

// constant definitions

}  // namespace srv

}  // namespace agv_interfaces


// Include directives for member types
// Member 'info'
#include "service_msgs/msg/detail/service_event_info__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__agv_interfaces__srv__TransferCommand_Event __attribute__((deprecated))
#else
# define DEPRECATED__agv_interfaces__srv__TransferCommand_Event __declspec(deprecated)
#endif

namespace agv_interfaces
{

namespace srv
{

// message struct
template<class ContainerAllocator>
struct TransferCommand_Event_
{
  using Type = TransferCommand_Event_<ContainerAllocator>;

  explicit TransferCommand_Event_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : info(_init)
  {
    (void)_init;
  }

  explicit TransferCommand_Event_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : info(_alloc, _init)
  {
    (void)_init;
  }

  // field types and members
  using _info_type =
    service_msgs::msg::ServiceEventInfo_<ContainerAllocator>;
  _info_type info;
  using _request_type =
    rosidl_runtime_cpp::BoundedVector<agv_interfaces::srv::TransferCommand_Request_<ContainerAllocator>, 1, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<agv_interfaces::srv::TransferCommand_Request_<ContainerAllocator>>>;
  _request_type request;
  using _response_type =
    rosidl_runtime_cpp::BoundedVector<agv_interfaces::srv::TransferCommand_Response_<ContainerAllocator>, 1, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<agv_interfaces::srv::TransferCommand_Response_<ContainerAllocator>>>;
  _response_type response;

  // setters for named parameter idiom
  Type & set__info(
    const service_msgs::msg::ServiceEventInfo_<ContainerAllocator> & _arg)
  {
    this->info = _arg;
    return *this;
  }
  Type & set__request(
    const rosidl_runtime_cpp::BoundedVector<agv_interfaces::srv::TransferCommand_Request_<ContainerAllocator>, 1, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<agv_interfaces::srv::TransferCommand_Request_<ContainerAllocator>>> & _arg)
  {
    this->request = _arg;
    return *this;
  }
  Type & set__response(
    const rosidl_runtime_cpp::BoundedVector<agv_interfaces::srv::TransferCommand_Response_<ContainerAllocator>, 1, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<agv_interfaces::srv::TransferCommand_Response_<ContainerAllocator>>> & _arg)
  {
    this->response = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    agv_interfaces::srv::TransferCommand_Event_<ContainerAllocator> *;
  using ConstRawPtr =
    const agv_interfaces::srv::TransferCommand_Event_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<agv_interfaces::srv::TransferCommand_Event_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<agv_interfaces::srv::TransferCommand_Event_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      agv_interfaces::srv::TransferCommand_Event_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<agv_interfaces::srv::TransferCommand_Event_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      agv_interfaces::srv::TransferCommand_Event_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<agv_interfaces::srv::TransferCommand_Event_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<agv_interfaces::srv::TransferCommand_Event_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<agv_interfaces::srv::TransferCommand_Event_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__agv_interfaces__srv__TransferCommand_Event
    std::shared_ptr<agv_interfaces::srv::TransferCommand_Event_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__agv_interfaces__srv__TransferCommand_Event
    std::shared_ptr<agv_interfaces::srv::TransferCommand_Event_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const TransferCommand_Event_ & other) const
  {
    if (this->info != other.info) {
      return false;
    }
    if (this->request != other.request) {
      return false;
    }
    if (this->response != other.response) {
      return false;
    }
    return true;
  }
  bool operator!=(const TransferCommand_Event_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct TransferCommand_Event_

// alias to use template instance with default allocator
using TransferCommand_Event =
  agv_interfaces::srv::TransferCommand_Event_<std::allocator<void>>;

// constant definitions

}  // namespace srv

}  // namespace agv_interfaces

namespace agv_interfaces
{

namespace srv
{

struct TransferCommand
{
  using Request = agv_interfaces::srv::TransferCommand_Request;
  using Response = agv_interfaces::srv::TransferCommand_Response;
  using Event = agv_interfaces::srv::TransferCommand_Event;
};

}  // namespace srv

}  // namespace agv_interfaces

#endif  // AGV_INTERFACES__SRV__DETAIL__TRANSFER_COMMAND__STRUCT_HPP_
