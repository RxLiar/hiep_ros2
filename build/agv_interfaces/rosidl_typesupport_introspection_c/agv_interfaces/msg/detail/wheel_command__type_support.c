// generated from rosidl_typesupport_introspection_c/resource/idl__type_support.c.em
// with input from agv_interfaces:msg/WheelCommand.idl
// generated code does not contain a copyright notice

#include <stddef.h>
#include "agv_interfaces/msg/detail/wheel_command__rosidl_typesupport_introspection_c.h"
#include "agv_interfaces/msg/rosidl_typesupport_introspection_c__visibility_control.h"
#include "rosidl_typesupport_introspection_c/field_types.h"
#include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/message_introspection.h"
#include "agv_interfaces/msg/detail/wheel_command__functions.h"
#include "agv_interfaces/msg/detail/wheel_command__struct.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/header.h"
// Member `header`
#include "std_msgs/msg/detail/header__rosidl_typesupport_introspection_c.h"

#ifdef __cplusplus
extern "C"
{
#endif

void agv_interfaces__msg__WheelCommand__rosidl_typesupport_introspection_c__WheelCommand_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  agv_interfaces__msg__WheelCommand__init(message_memory);
}

void agv_interfaces__msg__WheelCommand__rosidl_typesupport_introspection_c__WheelCommand_fini_function(void * message_memory)
{
  agv_interfaces__msg__WheelCommand__fini(message_memory);
}

static rosidl_typesupport_introspection_c__MessageMember agv_interfaces__msg__WheelCommand__rosidl_typesupport_introspection_c__WheelCommand_message_member_array[4] = {
  {
    "header",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces__msg__WheelCommand, header),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "left_rad_s",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces__msg__WheelCommand, left_rad_s),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "right_rad_s",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces__msg__WheelCommand, right_rad_s),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "enable",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_BOOLEAN,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces__msg__WheelCommand, enable),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers agv_interfaces__msg__WheelCommand__rosidl_typesupport_introspection_c__WheelCommand_message_members = {
  "agv_interfaces__msg",  // message namespace
  "WheelCommand",  // message name
  4,  // number of fields
  sizeof(agv_interfaces__msg__WheelCommand),
  false,  // has_any_key_member_
  agv_interfaces__msg__WheelCommand__rosidl_typesupport_introspection_c__WheelCommand_message_member_array,  // message members
  agv_interfaces__msg__WheelCommand__rosidl_typesupport_introspection_c__WheelCommand_init_function,  // function to initialize message memory (memory has to be allocated)
  agv_interfaces__msg__WheelCommand__rosidl_typesupport_introspection_c__WheelCommand_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t agv_interfaces__msg__WheelCommand__rosidl_typesupport_introspection_c__WheelCommand_message_type_support_handle = {
  0,
  &agv_interfaces__msg__WheelCommand__rosidl_typesupport_introspection_c__WheelCommand_message_members,
  get_message_typesupport_handle_function,
  &agv_interfaces__msg__WheelCommand__get_type_hash,
  &agv_interfaces__msg__WheelCommand__get_type_description,
  &agv_interfaces__msg__WheelCommand__get_type_description_sources,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_agv_interfaces
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, agv_interfaces, msg, WheelCommand)() {
  agv_interfaces__msg__WheelCommand__rosidl_typesupport_introspection_c__WheelCommand_message_member_array[0].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, std_msgs, msg, Header)();
  if (!agv_interfaces__msg__WheelCommand__rosidl_typesupport_introspection_c__WheelCommand_message_type_support_handle.typesupport_identifier) {
    agv_interfaces__msg__WheelCommand__rosidl_typesupport_introspection_c__WheelCommand_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &agv_interfaces__msg__WheelCommand__rosidl_typesupport_introspection_c__WheelCommand_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif
