// generated from rosidl_typesupport_introspection_c/resource/idl__type_support.c.em
// with input from agv_interfaces:msg/CommHealth.idl
// generated code does not contain a copyright notice

#include <stddef.h>
#include "agv_interfaces/msg/detail/comm_health__rosidl_typesupport_introspection_c.h"
#include "agv_interfaces/msg/rosidl_typesupport_introspection_c__visibility_control.h"
#include "rosidl_typesupport_introspection_c/field_types.h"
#include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/message_introspection.h"
#include "agv_interfaces/msg/detail/comm_health__functions.h"
#include "agv_interfaces/msg/detail/comm_health__struct.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/header.h"
// Member `header`
#include "std_msgs/msg/detail/header__rosidl_typesupport_introspection_c.h"
// Member `links`
#include "agv_interfaces/msg/comm_link.h"
// Member `links`
#include "agv_interfaces/msg/detail/comm_link__rosidl_typesupport_introspection_c.h"

#ifdef __cplusplus
extern "C"
{
#endif

void agv_interfaces__msg__CommHealth__rosidl_typesupport_introspection_c__CommHealth_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  agv_interfaces__msg__CommHealth__init(message_memory);
}

void agv_interfaces__msg__CommHealth__rosidl_typesupport_introspection_c__CommHealth_fini_function(void * message_memory)
{
  agv_interfaces__msg__CommHealth__fini(message_memory);
}

size_t agv_interfaces__msg__CommHealth__rosidl_typesupport_introspection_c__size_function__CommHealth__links(
  const void * untyped_member)
{
  const agv_interfaces__msg__CommLink__Sequence * member =
    (const agv_interfaces__msg__CommLink__Sequence *)(untyped_member);
  return member->size;
}

const void * agv_interfaces__msg__CommHealth__rosidl_typesupport_introspection_c__get_const_function__CommHealth__links(
  const void * untyped_member, size_t index)
{
  const agv_interfaces__msg__CommLink__Sequence * member =
    (const agv_interfaces__msg__CommLink__Sequence *)(untyped_member);
  return &member->data[index];
}

void * agv_interfaces__msg__CommHealth__rosidl_typesupport_introspection_c__get_function__CommHealth__links(
  void * untyped_member, size_t index)
{
  agv_interfaces__msg__CommLink__Sequence * member =
    (agv_interfaces__msg__CommLink__Sequence *)(untyped_member);
  return &member->data[index];
}

void agv_interfaces__msg__CommHealth__rosidl_typesupport_introspection_c__fetch_function__CommHealth__links(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const agv_interfaces__msg__CommLink * item =
    ((const agv_interfaces__msg__CommLink *)
    agv_interfaces__msg__CommHealth__rosidl_typesupport_introspection_c__get_const_function__CommHealth__links(untyped_member, index));
  agv_interfaces__msg__CommLink * value =
    (agv_interfaces__msg__CommLink *)(untyped_value);
  *value = *item;
}

void agv_interfaces__msg__CommHealth__rosidl_typesupport_introspection_c__assign_function__CommHealth__links(
  void * untyped_member, size_t index, const void * untyped_value)
{
  agv_interfaces__msg__CommLink * item =
    ((agv_interfaces__msg__CommLink *)
    agv_interfaces__msg__CommHealth__rosidl_typesupport_introspection_c__get_function__CommHealth__links(untyped_member, index));
  const agv_interfaces__msg__CommLink * value =
    (const agv_interfaces__msg__CommLink *)(untyped_value);
  *item = *value;
}

bool agv_interfaces__msg__CommHealth__rosidl_typesupport_introspection_c__resize_function__CommHealth__links(
  void * untyped_member, size_t size)
{
  agv_interfaces__msg__CommLink__Sequence * member =
    (agv_interfaces__msg__CommLink__Sequence *)(untyped_member);
  agv_interfaces__msg__CommLink__Sequence__fini(member);
  return agv_interfaces__msg__CommLink__Sequence__init(member, size);
}

static rosidl_typesupport_introspection_c__MessageMember agv_interfaces__msg__CommHealth__rosidl_typesupport_introspection_c__CommHealth_message_member_array[2] = {
  {
    "header",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces__msg__CommHealth, header),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "links",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is key
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces__msg__CommHealth, links),  // bytes offset in struct
    NULL,  // default value
    agv_interfaces__msg__CommHealth__rosidl_typesupport_introspection_c__size_function__CommHealth__links,  // size() function pointer
    agv_interfaces__msg__CommHealth__rosidl_typesupport_introspection_c__get_const_function__CommHealth__links,  // get_const(index) function pointer
    agv_interfaces__msg__CommHealth__rosidl_typesupport_introspection_c__get_function__CommHealth__links,  // get(index) function pointer
    agv_interfaces__msg__CommHealth__rosidl_typesupport_introspection_c__fetch_function__CommHealth__links,  // fetch(index, &value) function pointer
    agv_interfaces__msg__CommHealth__rosidl_typesupport_introspection_c__assign_function__CommHealth__links,  // assign(index, value) function pointer
    agv_interfaces__msg__CommHealth__rosidl_typesupport_introspection_c__resize_function__CommHealth__links  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers agv_interfaces__msg__CommHealth__rosidl_typesupport_introspection_c__CommHealth_message_members = {
  "agv_interfaces__msg",  // message namespace
  "CommHealth",  // message name
  2,  // number of fields
  sizeof(agv_interfaces__msg__CommHealth),
  false,  // has_any_key_member_
  agv_interfaces__msg__CommHealth__rosidl_typesupport_introspection_c__CommHealth_message_member_array,  // message members
  agv_interfaces__msg__CommHealth__rosidl_typesupport_introspection_c__CommHealth_init_function,  // function to initialize message memory (memory has to be allocated)
  agv_interfaces__msg__CommHealth__rosidl_typesupport_introspection_c__CommHealth_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t agv_interfaces__msg__CommHealth__rosidl_typesupport_introspection_c__CommHealth_message_type_support_handle = {
  0,
  &agv_interfaces__msg__CommHealth__rosidl_typesupport_introspection_c__CommHealth_message_members,
  get_message_typesupport_handle_function,
  &agv_interfaces__msg__CommHealth__get_type_hash,
  &agv_interfaces__msg__CommHealth__get_type_description,
  &agv_interfaces__msg__CommHealth__get_type_description_sources,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_agv_interfaces
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, agv_interfaces, msg, CommHealth)() {
  agv_interfaces__msg__CommHealth__rosidl_typesupport_introspection_c__CommHealth_message_member_array[0].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, std_msgs, msg, Header)();
  agv_interfaces__msg__CommHealth__rosidl_typesupport_introspection_c__CommHealth_message_member_array[1].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, agv_interfaces, msg, CommLink)();
  if (!agv_interfaces__msg__CommHealth__rosidl_typesupport_introspection_c__CommHealth_message_type_support_handle.typesupport_identifier) {
    agv_interfaces__msg__CommHealth__rosidl_typesupport_introspection_c__CommHealth_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &agv_interfaces__msg__CommHealth__rosidl_typesupport_introspection_c__CommHealth_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif
