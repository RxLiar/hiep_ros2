// generated from rosidl_typesupport_introspection_cpp/resource/idl__type_support.cpp.em
// with input from agv_interfaces:msg/ActiveErrors.idl
// generated code does not contain a copyright notice

#include "array"
#include "cstddef"
#include "string"
#include "vector"
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rosidl_typesupport_cpp/message_type_support.hpp"
#include "rosidl_typesupport_interface/macros.h"
#include "agv_interfaces/msg/detail/active_errors__functions.h"
#include "agv_interfaces/msg/detail/active_errors__struct.hpp"
#include "rosidl_typesupport_introspection_cpp/field_types.hpp"
#include "rosidl_typesupport_introspection_cpp/identifier.hpp"
#include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"
#include "rosidl_typesupport_introspection_cpp/message_type_support_decl.hpp"
#include "rosidl_typesupport_introspection_cpp/visibility_control.h"

namespace agv_interfaces
{

namespace msg
{

namespace rosidl_typesupport_introspection_cpp
{

void ActiveErrors_init_function(
  void * message_memory, rosidl_runtime_cpp::MessageInitialization _init)
{
  new (message_memory) agv_interfaces::msg::ActiveErrors(_init);
}

void ActiveErrors_fini_function(void * message_memory)
{
  auto typed_message = static_cast<agv_interfaces::msg::ActiveErrors *>(message_memory);
  typed_message->~ActiveErrors();
}

size_t size_function__ActiveErrors__errors(const void * untyped_member)
{
  const auto * member = reinterpret_cast<const std::vector<agv_interfaces::msg::ErrorEvent> *>(untyped_member);
  return member->size();
}

const void * get_const_function__ActiveErrors__errors(const void * untyped_member, size_t index)
{
  const auto & member =
    *reinterpret_cast<const std::vector<agv_interfaces::msg::ErrorEvent> *>(untyped_member);
  return &member[index];
}

void * get_function__ActiveErrors__errors(void * untyped_member, size_t index)
{
  auto & member =
    *reinterpret_cast<std::vector<agv_interfaces::msg::ErrorEvent> *>(untyped_member);
  return &member[index];
}

void fetch_function__ActiveErrors__errors(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const auto & item = *reinterpret_cast<const agv_interfaces::msg::ErrorEvent *>(
    get_const_function__ActiveErrors__errors(untyped_member, index));
  auto & value = *reinterpret_cast<agv_interfaces::msg::ErrorEvent *>(untyped_value);
  value = item;
}

void assign_function__ActiveErrors__errors(
  void * untyped_member, size_t index, const void * untyped_value)
{
  auto & item = *reinterpret_cast<agv_interfaces::msg::ErrorEvent *>(
    get_function__ActiveErrors__errors(untyped_member, index));
  const auto & value = *reinterpret_cast<const agv_interfaces::msg::ErrorEvent *>(untyped_value);
  item = value;
}

void resize_function__ActiveErrors__errors(void * untyped_member, size_t size)
{
  auto * member =
    reinterpret_cast<std::vector<agv_interfaces::msg::ErrorEvent> *>(untyped_member);
  member->resize(size);
}

static const ::rosidl_typesupport_introspection_cpp::MessageMember ActiveErrors_message_member_array[2] = {
  {
    "header",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<std_msgs::msg::Header>(),  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces::msg::ActiveErrors, header),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  },
  {
    "errors",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<agv_interfaces::msg::ErrorEvent>(),  // members of sub message
    false,  // is key
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces::msg::ActiveErrors, errors),  // bytes offset in struct
    nullptr,  // default value
    size_function__ActiveErrors__errors,  // size() function pointer
    get_const_function__ActiveErrors__errors,  // get_const(index) function pointer
    get_function__ActiveErrors__errors,  // get(index) function pointer
    fetch_function__ActiveErrors__errors,  // fetch(index, &value) function pointer
    assign_function__ActiveErrors__errors,  // assign(index, value) function pointer
    resize_function__ActiveErrors__errors  // resize(index) function pointer
  }
};

static const ::rosidl_typesupport_introspection_cpp::MessageMembers ActiveErrors_message_members = {
  "agv_interfaces::msg",  // message namespace
  "ActiveErrors",  // message name
  2,  // number of fields
  sizeof(agv_interfaces::msg::ActiveErrors),
  false,  // has_any_key_member_
  ActiveErrors_message_member_array,  // message members
  ActiveErrors_init_function,  // function to initialize message memory (memory has to be allocated)
  ActiveErrors_fini_function  // function to terminate message instance (will not free memory)
};

static const rosidl_message_type_support_t ActiveErrors_message_type_support_handle = {
  ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  &ActiveErrors_message_members,
  get_message_typesupport_handle_function,
  &agv_interfaces__msg__ActiveErrors__get_type_hash,
  &agv_interfaces__msg__ActiveErrors__get_type_description,
  &agv_interfaces__msg__ActiveErrors__get_type_description_sources,
};

}  // namespace rosidl_typesupport_introspection_cpp

}  // namespace msg

}  // namespace agv_interfaces


namespace rosidl_typesupport_introspection_cpp
{

template<>
ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<agv_interfaces::msg::ActiveErrors>()
{
  return &::agv_interfaces::msg::rosidl_typesupport_introspection_cpp::ActiveErrors_message_type_support_handle;
}

}  // namespace rosidl_typesupport_introspection_cpp

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, agv_interfaces, msg, ActiveErrors)() {
  return &::agv_interfaces::msg::rosidl_typesupport_introspection_cpp::ActiveErrors_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif
