// generated from rosidl_typesupport_introspection_c/resource/idl__type_support.c.em
// with input from agv_interfaces:msg/PlcCmdResult.idl
// generated code does not contain a copyright notice

#include <stddef.h>
#include "agv_interfaces/msg/detail/plc_cmd_result__rosidl_typesupport_introspection_c.h"
#include "agv_interfaces/msg/rosidl_typesupport_introspection_c__visibility_control.h"
#include "rosidl_typesupport_introspection_c/field_types.h"
#include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/message_introspection.h"
#include "agv_interfaces/msg/detail/plc_cmd_result__functions.h"
#include "agv_interfaces/msg/detail/plc_cmd_result__struct.h"


// Include directives for member types
// Member `stamp`
#include "builtin_interfaces/msg/time.h"
// Member `stamp`
#include "builtin_interfaces/msg/detail/time__rosidl_typesupport_introspection_c.h"
// Member `command`
// Member `description`
// Member `reason`
#include "rosidl_runtime_c/string_functions.h"

#ifdef __cplusplus
extern "C"
{
#endif

void agv_interfaces__msg__PlcCmdResult__rosidl_typesupport_introspection_c__PlcCmdResult_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  agv_interfaces__msg__PlcCmdResult__init(message_memory);
}

void agv_interfaces__msg__PlcCmdResult__rosidl_typesupport_introspection_c__PlcCmdResult_fini_function(void * message_memory)
{
  agv_interfaces__msg__PlcCmdResult__fini(message_memory);
}

static rosidl_typesupport_introspection_c__MessageMember agv_interfaces__msg__PlcCmdResult__rosidl_typesupport_introspection_c__PlcCmdResult_message_member_array[6] = {
  {
    "stamp",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces__msg__PlcCmdResult, stamp),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "command",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces__msg__PlcCmdResult, command),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "description",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces__msg__PlcCmdResult, description),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "ok",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_BOOLEAN,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces__msg__PlcCmdResult, ok),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "reason",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces__msg__PlcCmdResult, reason),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "latency_ms",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_FLOAT,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces__msg__PlcCmdResult, latency_ms),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers agv_interfaces__msg__PlcCmdResult__rosidl_typesupport_introspection_c__PlcCmdResult_message_members = {
  "agv_interfaces__msg",  // message namespace
  "PlcCmdResult",  // message name
  6,  // number of fields
  sizeof(agv_interfaces__msg__PlcCmdResult),
  false,  // has_any_key_member_
  agv_interfaces__msg__PlcCmdResult__rosidl_typesupport_introspection_c__PlcCmdResult_message_member_array,  // message members
  agv_interfaces__msg__PlcCmdResult__rosidl_typesupport_introspection_c__PlcCmdResult_init_function,  // function to initialize message memory (memory has to be allocated)
  agv_interfaces__msg__PlcCmdResult__rosidl_typesupport_introspection_c__PlcCmdResult_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t agv_interfaces__msg__PlcCmdResult__rosidl_typesupport_introspection_c__PlcCmdResult_message_type_support_handle = {
  0,
  &agv_interfaces__msg__PlcCmdResult__rosidl_typesupport_introspection_c__PlcCmdResult_message_members,
  get_message_typesupport_handle_function,
  &agv_interfaces__msg__PlcCmdResult__get_type_hash,
  &agv_interfaces__msg__PlcCmdResult__get_type_description,
  &agv_interfaces__msg__PlcCmdResult__get_type_description_sources,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_agv_interfaces
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, agv_interfaces, msg, PlcCmdResult)() {
  agv_interfaces__msg__PlcCmdResult__rosidl_typesupport_introspection_c__PlcCmdResult_message_member_array[0].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, builtin_interfaces, msg, Time)();
  if (!agv_interfaces__msg__PlcCmdResult__rosidl_typesupport_introspection_c__PlcCmdResult_message_type_support_handle.typesupport_identifier) {
    agv_interfaces__msg__PlcCmdResult__rosidl_typesupport_introspection_c__PlcCmdResult_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &agv_interfaces__msg__PlcCmdResult__rosidl_typesupport_introspection_c__PlcCmdResult_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif
