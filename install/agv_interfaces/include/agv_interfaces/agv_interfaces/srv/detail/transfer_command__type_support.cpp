// generated from rosidl_typesupport_introspection_cpp/resource/idl__type_support.cpp.em
// with input from agv_interfaces:srv/TransferCommand.idl
// generated code does not contain a copyright notice

#include "array"
#include "cstddef"
#include "string"
#include "vector"
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rosidl_typesupport_cpp/message_type_support.hpp"
#include "rosidl_typesupport_interface/macros.h"
#include "agv_interfaces/srv/detail/transfer_command__functions.h"
#include "agv_interfaces/srv/detail/transfer_command__struct.hpp"
#include "rosidl_typesupport_introspection_cpp/field_types.hpp"
#include "rosidl_typesupport_introspection_cpp/identifier.hpp"
#include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"
#include "rosidl_typesupport_introspection_cpp/message_type_support_decl.hpp"
#include "rosidl_typesupport_introspection_cpp/visibility_control.h"

namespace agv_interfaces
{

namespace srv
{

namespace rosidl_typesupport_introspection_cpp
{

void TransferCommand_Request_init_function(
  void * message_memory, rosidl_runtime_cpp::MessageInitialization _init)
{
  new (message_memory) agv_interfaces::srv::TransferCommand_Request(_init);
}

void TransferCommand_Request_fini_function(void * message_memory)
{
  auto typed_message = static_cast<agv_interfaces::srv::TransferCommand_Request *>(message_memory);
  typed_message->~TransferCommand_Request();
}

static const ::rosidl_typesupport_introspection_cpp::MessageMember TransferCommand_Request_message_member_array[5] = {
  {
    "order_id",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces::srv::TransferCommand_Request, order_id),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  },
  {
    "station_id",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces::srv::TransferCommand_Request, station_id),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  },
  {
    "action",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces::srv::TransferCommand_Request, action),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  },
  {
    "pallet_id",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces::srv::TransferCommand_Request, pallet_id),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  },
  {
    "timeout_s",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces::srv::TransferCommand_Request, timeout_s),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  }
};

static const ::rosidl_typesupport_introspection_cpp::MessageMembers TransferCommand_Request_message_members = {
  "agv_interfaces::srv",  // message namespace
  "TransferCommand_Request",  // message name
  5,  // number of fields
  sizeof(agv_interfaces::srv::TransferCommand_Request),
  false,  // has_any_key_member_
  TransferCommand_Request_message_member_array,  // message members
  TransferCommand_Request_init_function,  // function to initialize message memory (memory has to be allocated)
  TransferCommand_Request_fini_function  // function to terminate message instance (will not free memory)
};

static const rosidl_message_type_support_t TransferCommand_Request_message_type_support_handle = {
  ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  &TransferCommand_Request_message_members,
  get_message_typesupport_handle_function,
  &agv_interfaces__srv__TransferCommand_Request__get_type_hash,
  &agv_interfaces__srv__TransferCommand_Request__get_type_description,
  &agv_interfaces__srv__TransferCommand_Request__get_type_description_sources,
};

}  // namespace rosidl_typesupport_introspection_cpp

}  // namespace srv

}  // namespace agv_interfaces


namespace rosidl_typesupport_introspection_cpp
{

template<>
ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<agv_interfaces::srv::TransferCommand_Request>()
{
  return &::agv_interfaces::srv::rosidl_typesupport_introspection_cpp::TransferCommand_Request_message_type_support_handle;
}

}  // namespace rosidl_typesupport_introspection_cpp

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, agv_interfaces, srv, TransferCommand_Request)() {
  return &::agv_interfaces::srv::rosidl_typesupport_introspection_cpp::TransferCommand_Request_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif

// already included above
// #include "array"
// already included above
// #include "cstddef"
// already included above
// #include "string"
// already included above
// #include "vector"
// already included above
// #include "rosidl_runtime_c/message_type_support_struct.h"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support.hpp"
// already included above
// #include "rosidl_typesupport_interface/macros.h"
// already included above
// #include "agv_interfaces/srv/detail/transfer_command__functions.h"
// already included above
// #include "agv_interfaces/srv/detail/transfer_command__struct.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/field_types.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/identifier.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/message_type_support_decl.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/visibility_control.h"

namespace agv_interfaces
{

namespace srv
{

namespace rosidl_typesupport_introspection_cpp
{

void TransferCommand_Response_init_function(
  void * message_memory, rosidl_runtime_cpp::MessageInitialization _init)
{
  new (message_memory) agv_interfaces::srv::TransferCommand_Response(_init);
}

void TransferCommand_Response_fini_function(void * message_memory)
{
  auto typed_message = static_cast<agv_interfaces::srv::TransferCommand_Response *>(message_memory);
  typed_message->~TransferCommand_Response();
}

static const ::rosidl_typesupport_introspection_cpp::MessageMember TransferCommand_Response_message_member_array[2] = {
  {
    "accepted",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_BOOLEAN,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces::srv::TransferCommand_Response, accepted),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  },
  {
    "reason",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces::srv::TransferCommand_Response, reason),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  }
};

static const ::rosidl_typesupport_introspection_cpp::MessageMembers TransferCommand_Response_message_members = {
  "agv_interfaces::srv",  // message namespace
  "TransferCommand_Response",  // message name
  2,  // number of fields
  sizeof(agv_interfaces::srv::TransferCommand_Response),
  false,  // has_any_key_member_
  TransferCommand_Response_message_member_array,  // message members
  TransferCommand_Response_init_function,  // function to initialize message memory (memory has to be allocated)
  TransferCommand_Response_fini_function  // function to terminate message instance (will not free memory)
};

static const rosidl_message_type_support_t TransferCommand_Response_message_type_support_handle = {
  ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  &TransferCommand_Response_message_members,
  get_message_typesupport_handle_function,
  &agv_interfaces__srv__TransferCommand_Response__get_type_hash,
  &agv_interfaces__srv__TransferCommand_Response__get_type_description,
  &agv_interfaces__srv__TransferCommand_Response__get_type_description_sources,
};

}  // namespace rosidl_typesupport_introspection_cpp

}  // namespace srv

}  // namespace agv_interfaces


namespace rosidl_typesupport_introspection_cpp
{

template<>
ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<agv_interfaces::srv::TransferCommand_Response>()
{
  return &::agv_interfaces::srv::rosidl_typesupport_introspection_cpp::TransferCommand_Response_message_type_support_handle;
}

}  // namespace rosidl_typesupport_introspection_cpp

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, agv_interfaces, srv, TransferCommand_Response)() {
  return &::agv_interfaces::srv::rosidl_typesupport_introspection_cpp::TransferCommand_Response_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif

// already included above
// #include "array"
// already included above
// #include "cstddef"
// already included above
// #include "string"
// already included above
// #include "vector"
// already included above
// #include "rosidl_runtime_c/message_type_support_struct.h"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support.hpp"
// already included above
// #include "rosidl_typesupport_interface/macros.h"
// already included above
// #include "agv_interfaces/srv/detail/transfer_command__functions.h"
// already included above
// #include "agv_interfaces/srv/detail/transfer_command__struct.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/field_types.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/identifier.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/message_type_support_decl.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/visibility_control.h"

namespace agv_interfaces
{

namespace srv
{

namespace rosidl_typesupport_introspection_cpp
{

void TransferCommand_Event_init_function(
  void * message_memory, rosidl_runtime_cpp::MessageInitialization _init)
{
  new (message_memory) agv_interfaces::srv::TransferCommand_Event(_init);
}

void TransferCommand_Event_fini_function(void * message_memory)
{
  auto typed_message = static_cast<agv_interfaces::srv::TransferCommand_Event *>(message_memory);
  typed_message->~TransferCommand_Event();
}

size_t size_function__TransferCommand_Event__request(const void * untyped_member)
{
  const auto * member = reinterpret_cast<const std::vector<agv_interfaces::srv::TransferCommand_Request> *>(untyped_member);
  return member->size();
}

const void * get_const_function__TransferCommand_Event__request(const void * untyped_member, size_t index)
{
  const auto & member =
    *reinterpret_cast<const std::vector<agv_interfaces::srv::TransferCommand_Request> *>(untyped_member);
  return &member[index];
}

void * get_function__TransferCommand_Event__request(void * untyped_member, size_t index)
{
  auto & member =
    *reinterpret_cast<std::vector<agv_interfaces::srv::TransferCommand_Request> *>(untyped_member);
  return &member[index];
}

void fetch_function__TransferCommand_Event__request(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const auto & item = *reinterpret_cast<const agv_interfaces::srv::TransferCommand_Request *>(
    get_const_function__TransferCommand_Event__request(untyped_member, index));
  auto & value = *reinterpret_cast<agv_interfaces::srv::TransferCommand_Request *>(untyped_value);
  value = item;
}

void assign_function__TransferCommand_Event__request(
  void * untyped_member, size_t index, const void * untyped_value)
{
  auto & item = *reinterpret_cast<agv_interfaces::srv::TransferCommand_Request *>(
    get_function__TransferCommand_Event__request(untyped_member, index));
  const auto & value = *reinterpret_cast<const agv_interfaces::srv::TransferCommand_Request *>(untyped_value);
  item = value;
}

void resize_function__TransferCommand_Event__request(void * untyped_member, size_t size)
{
  auto * member =
    reinterpret_cast<std::vector<agv_interfaces::srv::TransferCommand_Request> *>(untyped_member);
  member->resize(size);
}

size_t size_function__TransferCommand_Event__response(const void * untyped_member)
{
  const auto * member = reinterpret_cast<const std::vector<agv_interfaces::srv::TransferCommand_Response> *>(untyped_member);
  return member->size();
}

const void * get_const_function__TransferCommand_Event__response(const void * untyped_member, size_t index)
{
  const auto & member =
    *reinterpret_cast<const std::vector<agv_interfaces::srv::TransferCommand_Response> *>(untyped_member);
  return &member[index];
}

void * get_function__TransferCommand_Event__response(void * untyped_member, size_t index)
{
  auto & member =
    *reinterpret_cast<std::vector<agv_interfaces::srv::TransferCommand_Response> *>(untyped_member);
  return &member[index];
}

void fetch_function__TransferCommand_Event__response(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const auto & item = *reinterpret_cast<const agv_interfaces::srv::TransferCommand_Response *>(
    get_const_function__TransferCommand_Event__response(untyped_member, index));
  auto & value = *reinterpret_cast<agv_interfaces::srv::TransferCommand_Response *>(untyped_value);
  value = item;
}

void assign_function__TransferCommand_Event__response(
  void * untyped_member, size_t index, const void * untyped_value)
{
  auto & item = *reinterpret_cast<agv_interfaces::srv::TransferCommand_Response *>(
    get_function__TransferCommand_Event__response(untyped_member, index));
  const auto & value = *reinterpret_cast<const agv_interfaces::srv::TransferCommand_Response *>(untyped_value);
  item = value;
}

void resize_function__TransferCommand_Event__response(void * untyped_member, size_t size)
{
  auto * member =
    reinterpret_cast<std::vector<agv_interfaces::srv::TransferCommand_Response> *>(untyped_member);
  member->resize(size);
}

static const ::rosidl_typesupport_introspection_cpp::MessageMember TransferCommand_Event_message_member_array[3] = {
  {
    "info",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<service_msgs::msg::ServiceEventInfo>(),  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces::srv::TransferCommand_Event, info),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  },
  {
    "request",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<agv_interfaces::srv::TransferCommand_Request>(),  // members of sub message
    false,  // is key
    true,  // is array
    1,  // array size
    true,  // is upper bound
    offsetof(agv_interfaces::srv::TransferCommand_Event, request),  // bytes offset in struct
    nullptr,  // default value
    size_function__TransferCommand_Event__request,  // size() function pointer
    get_const_function__TransferCommand_Event__request,  // get_const(index) function pointer
    get_function__TransferCommand_Event__request,  // get(index) function pointer
    fetch_function__TransferCommand_Event__request,  // fetch(index, &value) function pointer
    assign_function__TransferCommand_Event__request,  // assign(index, value) function pointer
    resize_function__TransferCommand_Event__request  // resize(index) function pointer
  },
  {
    "response",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<agv_interfaces::srv::TransferCommand_Response>(),  // members of sub message
    false,  // is key
    true,  // is array
    1,  // array size
    true,  // is upper bound
    offsetof(agv_interfaces::srv::TransferCommand_Event, response),  // bytes offset in struct
    nullptr,  // default value
    size_function__TransferCommand_Event__response,  // size() function pointer
    get_const_function__TransferCommand_Event__response,  // get_const(index) function pointer
    get_function__TransferCommand_Event__response,  // get(index) function pointer
    fetch_function__TransferCommand_Event__response,  // fetch(index, &value) function pointer
    assign_function__TransferCommand_Event__response,  // assign(index, value) function pointer
    resize_function__TransferCommand_Event__response  // resize(index) function pointer
  }
};

static const ::rosidl_typesupport_introspection_cpp::MessageMembers TransferCommand_Event_message_members = {
  "agv_interfaces::srv",  // message namespace
  "TransferCommand_Event",  // message name
  3,  // number of fields
  sizeof(agv_interfaces::srv::TransferCommand_Event),
  false,  // has_any_key_member_
  TransferCommand_Event_message_member_array,  // message members
  TransferCommand_Event_init_function,  // function to initialize message memory (memory has to be allocated)
  TransferCommand_Event_fini_function  // function to terminate message instance (will not free memory)
};

static const rosidl_message_type_support_t TransferCommand_Event_message_type_support_handle = {
  ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  &TransferCommand_Event_message_members,
  get_message_typesupport_handle_function,
  &agv_interfaces__srv__TransferCommand_Event__get_type_hash,
  &agv_interfaces__srv__TransferCommand_Event__get_type_description,
  &agv_interfaces__srv__TransferCommand_Event__get_type_description_sources,
};

}  // namespace rosidl_typesupport_introspection_cpp

}  // namespace srv

}  // namespace agv_interfaces


namespace rosidl_typesupport_introspection_cpp
{

template<>
ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<agv_interfaces::srv::TransferCommand_Event>()
{
  return &::agv_interfaces::srv::rosidl_typesupport_introspection_cpp::TransferCommand_Event_message_type_support_handle;
}

}  // namespace rosidl_typesupport_introspection_cpp

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, agv_interfaces, srv, TransferCommand_Event)() {
  return &::agv_interfaces::srv::rosidl_typesupport_introspection_cpp::TransferCommand_Event_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif

// already included above
// #include "rosidl_typesupport_cpp/message_type_support.hpp"
#include "rosidl_typesupport_cpp/service_type_support.hpp"
// already included above
// #include "rosidl_typesupport_interface/macros.h"
// already included above
// #include "rosidl_typesupport_introspection_cpp/visibility_control.h"
// already included above
// #include "agv_interfaces/srv/detail/transfer_command__functions.h"
// already included above
// #include "agv_interfaces/srv/detail/transfer_command__struct.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/identifier.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/message_type_support_decl.hpp"
#include "rosidl_typesupport_introspection_cpp/service_introspection.hpp"
#include "rosidl_typesupport_introspection_cpp/service_type_support_decl.hpp"

namespace agv_interfaces
{

namespace srv
{

namespace rosidl_typesupport_introspection_cpp
{

// this is intentionally not const to allow initialization later to prevent an initialization race
static ::rosidl_typesupport_introspection_cpp::ServiceMembers TransferCommand_service_members = {
  "agv_interfaces::srv",  // service namespace
  "TransferCommand",  // service name
  // the following fields are initialized below on first access
  // see get_service_type_support_handle<agv_interfaces::srv::TransferCommand>()
  nullptr,  // request message
  nullptr,  // response message
  nullptr,  // event message
};

static const rosidl_service_type_support_t TransferCommand_service_type_support_handle = {
  ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  &TransferCommand_service_members,
  get_service_typesupport_handle_function,
  ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<agv_interfaces::srv::TransferCommand_Request>(),
  ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<agv_interfaces::srv::TransferCommand_Response>(),
  ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<agv_interfaces::srv::TransferCommand_Event>(),
  &::rosidl_typesupport_cpp::service_create_event_message<agv_interfaces::srv::TransferCommand>,
  &::rosidl_typesupport_cpp::service_destroy_event_message<agv_interfaces::srv::TransferCommand>,
  &agv_interfaces__srv__TransferCommand__get_type_hash,
  &agv_interfaces__srv__TransferCommand__get_type_description,
  &agv_interfaces__srv__TransferCommand__get_type_description_sources,
};

}  // namespace rosidl_typesupport_introspection_cpp

}  // namespace srv

}  // namespace agv_interfaces


namespace rosidl_typesupport_introspection_cpp
{

template<>
ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_service_type_support_t *
get_service_type_support_handle<agv_interfaces::srv::TransferCommand>()
{
  // get a handle to the value to be returned
  auto service_type_support =
    &::agv_interfaces::srv::rosidl_typesupport_introspection_cpp::TransferCommand_service_type_support_handle;
  // get a non-const and properly typed version of the data void *
  auto service_members = const_cast<::rosidl_typesupport_introspection_cpp::ServiceMembers *>(
    static_cast<const ::rosidl_typesupport_introspection_cpp::ServiceMembers *>(
      service_type_support->data));
  // make sure all of the service_members are initialized
  // if they are not, initialize them
  if (
    service_members->request_members_ == nullptr ||
    service_members->response_members_ == nullptr ||
    service_members->event_members_ == nullptr)
  {
    // initialize the request_members_ with the static function from the external library
    service_members->request_members_ = static_cast<
      const ::rosidl_typesupport_introspection_cpp::MessageMembers *
      >(
      ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<
        ::agv_interfaces::srv::TransferCommand_Request
      >()->data
      );
    // initialize the response_members_ with the static function from the external library
    service_members->response_members_ = static_cast<
      const ::rosidl_typesupport_introspection_cpp::MessageMembers *
      >(
      ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<
        ::agv_interfaces::srv::TransferCommand_Response
      >()->data
      );
    // initialize the event_members_ with the static function from the external library
    service_members->event_members_ = static_cast<
      const ::rosidl_typesupport_introspection_cpp::MessageMembers *
      >(
      ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<
        ::agv_interfaces::srv::TransferCommand_Event
      >()->data
      );
  }
  // finally return the properly initialized service_type_support handle
  return service_type_support;
}

}  // namespace rosidl_typesupport_introspection_cpp

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_service_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, agv_interfaces, srv, TransferCommand)() {
  return ::rosidl_typesupport_introspection_cpp::get_service_type_support_handle<agv_interfaces::srv::TransferCommand>();
}

#ifdef __cplusplus
}
#endif
