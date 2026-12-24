// generated from rosidl_typesupport_introspection_c/resource/idl__type_support.c.em
// with input from agv_interfaces:msg/ConfigInfo.idl
// generated code does not contain a copyright notice

#include <stddef.h>
#include "agv_interfaces/msg/detail/config_info__rosidl_typesupport_introspection_c.h"
#include "agv_interfaces/msg/rosidl_typesupport_introspection_c__visibility_control.h"
#include "rosidl_typesupport_introspection_c/field_types.h"
#include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/message_introspection.h"
#include "agv_interfaces/msg/detail/config_info__functions.h"
#include "agv_interfaces/msg/detail/config_info__struct.h"


// Include directives for member types
// Member `loaded_at`
#include "builtin_interfaces/msg/time.h"
// Member `loaded_at`
#include "builtin_interfaces/msg/detail/time__rosidl_typesupport_introspection_c.h"
// Member `schema_version`
// Member `model`
// Member `robot_name`
// Member `config_version`
// Member `config_hash`
// Member `warnings`
#include "rosidl_runtime_c/string_functions.h"

#ifdef __cplusplus
extern "C"
{
#endif

void agv_interfaces__msg__ConfigInfo__rosidl_typesupport_introspection_c__ConfigInfo_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  agv_interfaces__msg__ConfigInfo__init(message_memory);
}

void agv_interfaces__msg__ConfigInfo__rosidl_typesupport_introspection_c__ConfigInfo_fini_function(void * message_memory)
{
  agv_interfaces__msg__ConfigInfo__fini(message_memory);
}

size_t agv_interfaces__msg__ConfigInfo__rosidl_typesupport_introspection_c__size_function__ConfigInfo__warnings(
  const void * untyped_member)
{
  const rosidl_runtime_c__String__Sequence * member =
    (const rosidl_runtime_c__String__Sequence *)(untyped_member);
  return member->size;
}

const void * agv_interfaces__msg__ConfigInfo__rosidl_typesupport_introspection_c__get_const_function__ConfigInfo__warnings(
  const void * untyped_member, size_t index)
{
  const rosidl_runtime_c__String__Sequence * member =
    (const rosidl_runtime_c__String__Sequence *)(untyped_member);
  return &member->data[index];
}

void * agv_interfaces__msg__ConfigInfo__rosidl_typesupport_introspection_c__get_function__ConfigInfo__warnings(
  void * untyped_member, size_t index)
{
  rosidl_runtime_c__String__Sequence * member =
    (rosidl_runtime_c__String__Sequence *)(untyped_member);
  return &member->data[index];
}

void agv_interfaces__msg__ConfigInfo__rosidl_typesupport_introspection_c__fetch_function__ConfigInfo__warnings(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const rosidl_runtime_c__String * item =
    ((const rosidl_runtime_c__String *)
    agv_interfaces__msg__ConfigInfo__rosidl_typesupport_introspection_c__get_const_function__ConfigInfo__warnings(untyped_member, index));
  rosidl_runtime_c__String * value =
    (rosidl_runtime_c__String *)(untyped_value);
  *value = *item;
}

void agv_interfaces__msg__ConfigInfo__rosidl_typesupport_introspection_c__assign_function__ConfigInfo__warnings(
  void * untyped_member, size_t index, const void * untyped_value)
{
  rosidl_runtime_c__String * item =
    ((rosidl_runtime_c__String *)
    agv_interfaces__msg__ConfigInfo__rosidl_typesupport_introspection_c__get_function__ConfigInfo__warnings(untyped_member, index));
  const rosidl_runtime_c__String * value =
    (const rosidl_runtime_c__String *)(untyped_value);
  *item = *value;
}

bool agv_interfaces__msg__ConfigInfo__rosidl_typesupport_introspection_c__resize_function__ConfigInfo__warnings(
  void * untyped_member, size_t size)
{
  rosidl_runtime_c__String__Sequence * member =
    (rosidl_runtime_c__String__Sequence *)(untyped_member);
  rosidl_runtime_c__String__Sequence__fini(member);
  return rosidl_runtime_c__String__Sequence__init(member, size);
}

static rosidl_typesupport_introspection_c__MessageMember agv_interfaces__msg__ConfigInfo__rosidl_typesupport_introspection_c__ConfigInfo_message_member_array[8] = {
  {
    "loaded_at",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces__msg__ConfigInfo, loaded_at),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "schema_version",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces__msg__ConfigInfo, schema_version),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "model",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces__msg__ConfigInfo, model),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "robot_name",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces__msg__ConfigInfo, robot_name),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "config_version",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces__msg__ConfigInfo, config_version),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "config_hash",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces__msg__ConfigInfo, config_hash),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "sources_verified",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_BOOLEAN,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces__msg__ConfigInfo, sources_verified),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "warnings",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is key
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces__msg__ConfigInfo, warnings),  // bytes offset in struct
    NULL,  // default value
    agv_interfaces__msg__ConfigInfo__rosidl_typesupport_introspection_c__size_function__ConfigInfo__warnings,  // size() function pointer
    agv_interfaces__msg__ConfigInfo__rosidl_typesupport_introspection_c__get_const_function__ConfigInfo__warnings,  // get_const(index) function pointer
    agv_interfaces__msg__ConfigInfo__rosidl_typesupport_introspection_c__get_function__ConfigInfo__warnings,  // get(index) function pointer
    agv_interfaces__msg__ConfigInfo__rosidl_typesupport_introspection_c__fetch_function__ConfigInfo__warnings,  // fetch(index, &value) function pointer
    agv_interfaces__msg__ConfigInfo__rosidl_typesupport_introspection_c__assign_function__ConfigInfo__warnings,  // assign(index, value) function pointer
    agv_interfaces__msg__ConfigInfo__rosidl_typesupport_introspection_c__resize_function__ConfigInfo__warnings  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers agv_interfaces__msg__ConfigInfo__rosidl_typesupport_introspection_c__ConfigInfo_message_members = {
  "agv_interfaces__msg",  // message namespace
  "ConfigInfo",  // message name
  8,  // number of fields
  sizeof(agv_interfaces__msg__ConfigInfo),
  false,  // has_any_key_member_
  agv_interfaces__msg__ConfigInfo__rosidl_typesupport_introspection_c__ConfigInfo_message_member_array,  // message members
  agv_interfaces__msg__ConfigInfo__rosidl_typesupport_introspection_c__ConfigInfo_init_function,  // function to initialize message memory (memory has to be allocated)
  agv_interfaces__msg__ConfigInfo__rosidl_typesupport_introspection_c__ConfigInfo_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t agv_interfaces__msg__ConfigInfo__rosidl_typesupport_introspection_c__ConfigInfo_message_type_support_handle = {
  0,
  &agv_interfaces__msg__ConfigInfo__rosidl_typesupport_introspection_c__ConfigInfo_message_members,
  get_message_typesupport_handle_function,
  &agv_interfaces__msg__ConfigInfo__get_type_hash,
  &agv_interfaces__msg__ConfigInfo__get_type_description,
  &agv_interfaces__msg__ConfigInfo__get_type_description_sources,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_agv_interfaces
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, agv_interfaces, msg, ConfigInfo)() {
  agv_interfaces__msg__ConfigInfo__rosidl_typesupport_introspection_c__ConfigInfo_message_member_array[0].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, builtin_interfaces, msg, Time)();
  if (!agv_interfaces__msg__ConfigInfo__rosidl_typesupport_introspection_c__ConfigInfo_message_type_support_handle.typesupport_identifier) {
    agv_interfaces__msg__ConfigInfo__rosidl_typesupport_introspection_c__ConfigInfo_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &agv_interfaces__msg__ConfigInfo__rosidl_typesupport_introspection_c__ConfigInfo_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif
