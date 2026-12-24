// generated from rosidl_typesupport_introspection_c/resource/idl__type_support.c.em
// with input from agv_interfaces:srv/AcknowledgeError.idl
// generated code does not contain a copyright notice

#include <stddef.h>
#include "agv_interfaces/srv/detail/acknowledge_error__rosidl_typesupport_introspection_c.h"
#include "agv_interfaces/msg/rosidl_typesupport_introspection_c__visibility_control.h"
#include "rosidl_typesupport_introspection_c/field_types.h"
#include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/message_introspection.h"
#include "agv_interfaces/srv/detail/acknowledge_error__functions.h"
#include "agv_interfaces/srv/detail/acknowledge_error__struct.h"


// Include directives for member types
// Member `code`
// Member `operator_name`
#include "rosidl_runtime_c/string_functions.h"

#ifdef __cplusplus
extern "C"
{
#endif

void agv_interfaces__srv__AcknowledgeError_Request__rosidl_typesupport_introspection_c__AcknowledgeError_Request_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  agv_interfaces__srv__AcknowledgeError_Request__init(message_memory);
}

void agv_interfaces__srv__AcknowledgeError_Request__rosidl_typesupport_introspection_c__AcknowledgeError_Request_fini_function(void * message_memory)
{
  agv_interfaces__srv__AcknowledgeError_Request__fini(message_memory);
}

static rosidl_typesupport_introspection_c__MessageMember agv_interfaces__srv__AcknowledgeError_Request__rosidl_typesupport_introspection_c__AcknowledgeError_Request_message_member_array[2] = {
  {
    "code",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces__srv__AcknowledgeError_Request, code),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "operator_name",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces__srv__AcknowledgeError_Request, operator_name),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers agv_interfaces__srv__AcknowledgeError_Request__rosidl_typesupport_introspection_c__AcknowledgeError_Request_message_members = {
  "agv_interfaces__srv",  // message namespace
  "AcknowledgeError_Request",  // message name
  2,  // number of fields
  sizeof(agv_interfaces__srv__AcknowledgeError_Request),
  false,  // has_any_key_member_
  agv_interfaces__srv__AcknowledgeError_Request__rosidl_typesupport_introspection_c__AcknowledgeError_Request_message_member_array,  // message members
  agv_interfaces__srv__AcknowledgeError_Request__rosidl_typesupport_introspection_c__AcknowledgeError_Request_init_function,  // function to initialize message memory (memory has to be allocated)
  agv_interfaces__srv__AcknowledgeError_Request__rosidl_typesupport_introspection_c__AcknowledgeError_Request_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t agv_interfaces__srv__AcknowledgeError_Request__rosidl_typesupport_introspection_c__AcknowledgeError_Request_message_type_support_handle = {
  0,
  &agv_interfaces__srv__AcknowledgeError_Request__rosidl_typesupport_introspection_c__AcknowledgeError_Request_message_members,
  get_message_typesupport_handle_function,
  &agv_interfaces__srv__AcknowledgeError_Request__get_type_hash,
  &agv_interfaces__srv__AcknowledgeError_Request__get_type_description,
  &agv_interfaces__srv__AcknowledgeError_Request__get_type_description_sources,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_agv_interfaces
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, agv_interfaces, srv, AcknowledgeError_Request)() {
  if (!agv_interfaces__srv__AcknowledgeError_Request__rosidl_typesupport_introspection_c__AcknowledgeError_Request_message_type_support_handle.typesupport_identifier) {
    agv_interfaces__srv__AcknowledgeError_Request__rosidl_typesupport_introspection_c__AcknowledgeError_Request_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &agv_interfaces__srv__AcknowledgeError_Request__rosidl_typesupport_introspection_c__AcknowledgeError_Request_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif

// already included above
// #include <stddef.h>
// already included above
// #include "agv_interfaces/srv/detail/acknowledge_error__rosidl_typesupport_introspection_c.h"
// already included above
// #include "agv_interfaces/msg/rosidl_typesupport_introspection_c__visibility_control.h"
// already included above
// #include "rosidl_typesupport_introspection_c/field_types.h"
// already included above
// #include "rosidl_typesupport_introspection_c/identifier.h"
// already included above
// #include "rosidl_typesupport_introspection_c/message_introspection.h"
// already included above
// #include "agv_interfaces/srv/detail/acknowledge_error__functions.h"
// already included above
// #include "agv_interfaces/srv/detail/acknowledge_error__struct.h"


// Include directives for member types
// Member `reason`
// already included above
// #include "rosidl_runtime_c/string_functions.h"

#ifdef __cplusplus
extern "C"
{
#endif

void agv_interfaces__srv__AcknowledgeError_Response__rosidl_typesupport_introspection_c__AcknowledgeError_Response_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  agv_interfaces__srv__AcknowledgeError_Response__init(message_memory);
}

void agv_interfaces__srv__AcknowledgeError_Response__rosidl_typesupport_introspection_c__AcknowledgeError_Response_fini_function(void * message_memory)
{
  agv_interfaces__srv__AcknowledgeError_Response__fini(message_memory);
}

static rosidl_typesupport_introspection_c__MessageMember agv_interfaces__srv__AcknowledgeError_Response__rosidl_typesupport_introspection_c__AcknowledgeError_Response_message_member_array[2] = {
  {
    "accepted",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_BOOLEAN,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces__srv__AcknowledgeError_Response, accepted),  // bytes offset in struct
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
    offsetof(agv_interfaces__srv__AcknowledgeError_Response, reason),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers agv_interfaces__srv__AcknowledgeError_Response__rosidl_typesupport_introspection_c__AcknowledgeError_Response_message_members = {
  "agv_interfaces__srv",  // message namespace
  "AcknowledgeError_Response",  // message name
  2,  // number of fields
  sizeof(agv_interfaces__srv__AcknowledgeError_Response),
  false,  // has_any_key_member_
  agv_interfaces__srv__AcknowledgeError_Response__rosidl_typesupport_introspection_c__AcknowledgeError_Response_message_member_array,  // message members
  agv_interfaces__srv__AcknowledgeError_Response__rosidl_typesupport_introspection_c__AcknowledgeError_Response_init_function,  // function to initialize message memory (memory has to be allocated)
  agv_interfaces__srv__AcknowledgeError_Response__rosidl_typesupport_introspection_c__AcknowledgeError_Response_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t agv_interfaces__srv__AcknowledgeError_Response__rosidl_typesupport_introspection_c__AcknowledgeError_Response_message_type_support_handle = {
  0,
  &agv_interfaces__srv__AcknowledgeError_Response__rosidl_typesupport_introspection_c__AcknowledgeError_Response_message_members,
  get_message_typesupport_handle_function,
  &agv_interfaces__srv__AcknowledgeError_Response__get_type_hash,
  &agv_interfaces__srv__AcknowledgeError_Response__get_type_description,
  &agv_interfaces__srv__AcknowledgeError_Response__get_type_description_sources,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_agv_interfaces
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, agv_interfaces, srv, AcknowledgeError_Response)() {
  if (!agv_interfaces__srv__AcknowledgeError_Response__rosidl_typesupport_introspection_c__AcknowledgeError_Response_message_type_support_handle.typesupport_identifier) {
    agv_interfaces__srv__AcknowledgeError_Response__rosidl_typesupport_introspection_c__AcknowledgeError_Response_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &agv_interfaces__srv__AcknowledgeError_Response__rosidl_typesupport_introspection_c__AcknowledgeError_Response_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif

// already included above
// #include <stddef.h>
// already included above
// #include "agv_interfaces/srv/detail/acknowledge_error__rosidl_typesupport_introspection_c.h"
// already included above
// #include "agv_interfaces/msg/rosidl_typesupport_introspection_c__visibility_control.h"
// already included above
// #include "rosidl_typesupport_introspection_c/field_types.h"
// already included above
// #include "rosidl_typesupport_introspection_c/identifier.h"
// already included above
// #include "rosidl_typesupport_introspection_c/message_introspection.h"
// already included above
// #include "agv_interfaces/srv/detail/acknowledge_error__functions.h"
// already included above
// #include "agv_interfaces/srv/detail/acknowledge_error__struct.h"


// Include directives for member types
// Member `info`
#include "service_msgs/msg/service_event_info.h"
// Member `info`
#include "service_msgs/msg/detail/service_event_info__rosidl_typesupport_introspection_c.h"
// Member `request`
// Member `response`
#include "agv_interfaces/srv/acknowledge_error.h"
// Member `request`
// Member `response`
// already included above
// #include "agv_interfaces/srv/detail/acknowledge_error__rosidl_typesupport_introspection_c.h"

#ifdef __cplusplus
extern "C"
{
#endif

void agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__AcknowledgeError_Event_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  agv_interfaces__srv__AcknowledgeError_Event__init(message_memory);
}

void agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__AcknowledgeError_Event_fini_function(void * message_memory)
{
  agv_interfaces__srv__AcknowledgeError_Event__fini(message_memory);
}

size_t agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__size_function__AcknowledgeError_Event__request(
  const void * untyped_member)
{
  const agv_interfaces__srv__AcknowledgeError_Request__Sequence * member =
    (const agv_interfaces__srv__AcknowledgeError_Request__Sequence *)(untyped_member);
  return member->size;
}

const void * agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__get_const_function__AcknowledgeError_Event__request(
  const void * untyped_member, size_t index)
{
  const agv_interfaces__srv__AcknowledgeError_Request__Sequence * member =
    (const agv_interfaces__srv__AcknowledgeError_Request__Sequence *)(untyped_member);
  return &member->data[index];
}

void * agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__get_function__AcknowledgeError_Event__request(
  void * untyped_member, size_t index)
{
  agv_interfaces__srv__AcknowledgeError_Request__Sequence * member =
    (agv_interfaces__srv__AcknowledgeError_Request__Sequence *)(untyped_member);
  return &member->data[index];
}

void agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__fetch_function__AcknowledgeError_Event__request(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const agv_interfaces__srv__AcknowledgeError_Request * item =
    ((const agv_interfaces__srv__AcknowledgeError_Request *)
    agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__get_const_function__AcknowledgeError_Event__request(untyped_member, index));
  agv_interfaces__srv__AcknowledgeError_Request * value =
    (agv_interfaces__srv__AcknowledgeError_Request *)(untyped_value);
  *value = *item;
}

void agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__assign_function__AcknowledgeError_Event__request(
  void * untyped_member, size_t index, const void * untyped_value)
{
  agv_interfaces__srv__AcknowledgeError_Request * item =
    ((agv_interfaces__srv__AcknowledgeError_Request *)
    agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__get_function__AcknowledgeError_Event__request(untyped_member, index));
  const agv_interfaces__srv__AcknowledgeError_Request * value =
    (const agv_interfaces__srv__AcknowledgeError_Request *)(untyped_value);
  *item = *value;
}

bool agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__resize_function__AcknowledgeError_Event__request(
  void * untyped_member, size_t size)
{
  agv_interfaces__srv__AcknowledgeError_Request__Sequence * member =
    (agv_interfaces__srv__AcknowledgeError_Request__Sequence *)(untyped_member);
  agv_interfaces__srv__AcknowledgeError_Request__Sequence__fini(member);
  return agv_interfaces__srv__AcknowledgeError_Request__Sequence__init(member, size);
}

size_t agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__size_function__AcknowledgeError_Event__response(
  const void * untyped_member)
{
  const agv_interfaces__srv__AcknowledgeError_Response__Sequence * member =
    (const agv_interfaces__srv__AcknowledgeError_Response__Sequence *)(untyped_member);
  return member->size;
}

const void * agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__get_const_function__AcknowledgeError_Event__response(
  const void * untyped_member, size_t index)
{
  const agv_interfaces__srv__AcknowledgeError_Response__Sequence * member =
    (const agv_interfaces__srv__AcknowledgeError_Response__Sequence *)(untyped_member);
  return &member->data[index];
}

void * agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__get_function__AcknowledgeError_Event__response(
  void * untyped_member, size_t index)
{
  agv_interfaces__srv__AcknowledgeError_Response__Sequence * member =
    (agv_interfaces__srv__AcknowledgeError_Response__Sequence *)(untyped_member);
  return &member->data[index];
}

void agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__fetch_function__AcknowledgeError_Event__response(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const agv_interfaces__srv__AcknowledgeError_Response * item =
    ((const agv_interfaces__srv__AcknowledgeError_Response *)
    agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__get_const_function__AcknowledgeError_Event__response(untyped_member, index));
  agv_interfaces__srv__AcknowledgeError_Response * value =
    (agv_interfaces__srv__AcknowledgeError_Response *)(untyped_value);
  *value = *item;
}

void agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__assign_function__AcknowledgeError_Event__response(
  void * untyped_member, size_t index, const void * untyped_value)
{
  agv_interfaces__srv__AcknowledgeError_Response * item =
    ((agv_interfaces__srv__AcknowledgeError_Response *)
    agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__get_function__AcknowledgeError_Event__response(untyped_member, index));
  const agv_interfaces__srv__AcknowledgeError_Response * value =
    (const agv_interfaces__srv__AcknowledgeError_Response *)(untyped_value);
  *item = *value;
}

bool agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__resize_function__AcknowledgeError_Event__response(
  void * untyped_member, size_t size)
{
  agv_interfaces__srv__AcknowledgeError_Response__Sequence * member =
    (agv_interfaces__srv__AcknowledgeError_Response__Sequence *)(untyped_member);
  agv_interfaces__srv__AcknowledgeError_Response__Sequence__fini(member);
  return agv_interfaces__srv__AcknowledgeError_Response__Sequence__init(member, size);
}

static rosidl_typesupport_introspection_c__MessageMember agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__AcknowledgeError_Event_message_member_array[3] = {
  {
    "info",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(agv_interfaces__srv__AcknowledgeError_Event, info),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "request",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is key
    true,  // is array
    1,  // array size
    true,  // is upper bound
    offsetof(agv_interfaces__srv__AcknowledgeError_Event, request),  // bytes offset in struct
    NULL,  // default value
    agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__size_function__AcknowledgeError_Event__request,  // size() function pointer
    agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__get_const_function__AcknowledgeError_Event__request,  // get_const(index) function pointer
    agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__get_function__AcknowledgeError_Event__request,  // get(index) function pointer
    agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__fetch_function__AcknowledgeError_Event__request,  // fetch(index, &value) function pointer
    agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__assign_function__AcknowledgeError_Event__request,  // assign(index, value) function pointer
    agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__resize_function__AcknowledgeError_Event__request  // resize(index) function pointer
  },
  {
    "response",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is key
    true,  // is array
    1,  // array size
    true,  // is upper bound
    offsetof(agv_interfaces__srv__AcknowledgeError_Event, response),  // bytes offset in struct
    NULL,  // default value
    agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__size_function__AcknowledgeError_Event__response,  // size() function pointer
    agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__get_const_function__AcknowledgeError_Event__response,  // get_const(index) function pointer
    agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__get_function__AcknowledgeError_Event__response,  // get(index) function pointer
    agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__fetch_function__AcknowledgeError_Event__response,  // fetch(index, &value) function pointer
    agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__assign_function__AcknowledgeError_Event__response,  // assign(index, value) function pointer
    agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__resize_function__AcknowledgeError_Event__response  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__AcknowledgeError_Event_message_members = {
  "agv_interfaces__srv",  // message namespace
  "AcknowledgeError_Event",  // message name
  3,  // number of fields
  sizeof(agv_interfaces__srv__AcknowledgeError_Event),
  false,  // has_any_key_member_
  agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__AcknowledgeError_Event_message_member_array,  // message members
  agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__AcknowledgeError_Event_init_function,  // function to initialize message memory (memory has to be allocated)
  agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__AcknowledgeError_Event_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__AcknowledgeError_Event_message_type_support_handle = {
  0,
  &agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__AcknowledgeError_Event_message_members,
  get_message_typesupport_handle_function,
  &agv_interfaces__srv__AcknowledgeError_Event__get_type_hash,
  &agv_interfaces__srv__AcknowledgeError_Event__get_type_description,
  &agv_interfaces__srv__AcknowledgeError_Event__get_type_description_sources,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_agv_interfaces
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, agv_interfaces, srv, AcknowledgeError_Event)() {
  agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__AcknowledgeError_Event_message_member_array[0].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, service_msgs, msg, ServiceEventInfo)();
  agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__AcknowledgeError_Event_message_member_array[1].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, agv_interfaces, srv, AcknowledgeError_Request)();
  agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__AcknowledgeError_Event_message_member_array[2].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, agv_interfaces, srv, AcknowledgeError_Response)();
  if (!agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__AcknowledgeError_Event_message_type_support_handle.typesupport_identifier) {
    agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__AcknowledgeError_Event_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__AcknowledgeError_Event_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif

#include "rosidl_runtime_c/service_type_support_struct.h"
// already included above
// #include "agv_interfaces/msg/rosidl_typesupport_introspection_c__visibility_control.h"
// already included above
// #include "agv_interfaces/srv/detail/acknowledge_error__rosidl_typesupport_introspection_c.h"
// already included above
// #include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/service_introspection.h"

// this is intentionally not const to allow initialization later to prevent an initialization race
static rosidl_typesupport_introspection_c__ServiceMembers agv_interfaces__srv__detail__acknowledge_error__rosidl_typesupport_introspection_c__AcknowledgeError_service_members = {
  "agv_interfaces__srv",  // service namespace
  "AcknowledgeError",  // service name
  // the following fields are initialized below on first access
  NULL,  // request message
  // agv_interfaces__srv__detail__acknowledge_error__rosidl_typesupport_introspection_c__AcknowledgeError_Request_message_type_support_handle,
  NULL,  // response message
  // agv_interfaces__srv__detail__acknowledge_error__rosidl_typesupport_introspection_c__AcknowledgeError_Response_message_type_support_handle
  NULL  // event_message
  // agv_interfaces__srv__detail__acknowledge_error__rosidl_typesupport_introspection_c__AcknowledgeError_Response_message_type_support_handle
};


static rosidl_service_type_support_t agv_interfaces__srv__detail__acknowledge_error__rosidl_typesupport_introspection_c__AcknowledgeError_service_type_support_handle = {
  0,
  &agv_interfaces__srv__detail__acknowledge_error__rosidl_typesupport_introspection_c__AcknowledgeError_service_members,
  get_service_typesupport_handle_function,
  &agv_interfaces__srv__AcknowledgeError_Request__rosidl_typesupport_introspection_c__AcknowledgeError_Request_message_type_support_handle,
  &agv_interfaces__srv__AcknowledgeError_Response__rosidl_typesupport_introspection_c__AcknowledgeError_Response_message_type_support_handle,
  &agv_interfaces__srv__AcknowledgeError_Event__rosidl_typesupport_introspection_c__AcknowledgeError_Event_message_type_support_handle,
  ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_CREATE_EVENT_MESSAGE_SYMBOL_NAME(
    rosidl_typesupport_c,
    agv_interfaces,
    srv,
    AcknowledgeError
  ),
  ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_DESTROY_EVENT_MESSAGE_SYMBOL_NAME(
    rosidl_typesupport_c,
    agv_interfaces,
    srv,
    AcknowledgeError
  ),
  &agv_interfaces__srv__AcknowledgeError__get_type_hash,
  &agv_interfaces__srv__AcknowledgeError__get_type_description,
  &agv_interfaces__srv__AcknowledgeError__get_type_description_sources,
};

// Forward declaration of message type support functions for service members
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, agv_interfaces, srv, AcknowledgeError_Request)(void);

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, agv_interfaces, srv, AcknowledgeError_Response)(void);

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, agv_interfaces, srv, AcknowledgeError_Event)(void);

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_agv_interfaces
const rosidl_service_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_introspection_c, agv_interfaces, srv, AcknowledgeError)(void) {
  if (!agv_interfaces__srv__detail__acknowledge_error__rosidl_typesupport_introspection_c__AcknowledgeError_service_type_support_handle.typesupport_identifier) {
    agv_interfaces__srv__detail__acknowledge_error__rosidl_typesupport_introspection_c__AcknowledgeError_service_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  rosidl_typesupport_introspection_c__ServiceMembers * service_members =
    (rosidl_typesupport_introspection_c__ServiceMembers *)agv_interfaces__srv__detail__acknowledge_error__rosidl_typesupport_introspection_c__AcknowledgeError_service_type_support_handle.data;

  if (!service_members->request_members_) {
    service_members->request_members_ =
      (const rosidl_typesupport_introspection_c__MessageMembers *)
      ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, agv_interfaces, srv, AcknowledgeError_Request)()->data;
  }
  if (!service_members->response_members_) {
    service_members->response_members_ =
      (const rosidl_typesupport_introspection_c__MessageMembers *)
      ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, agv_interfaces, srv, AcknowledgeError_Response)()->data;
  }
  if (!service_members->event_members_) {
    service_members->event_members_ =
      (const rosidl_typesupport_introspection_c__MessageMembers *)
      ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, agv_interfaces, srv, AcknowledgeError_Event)()->data;
  }

  return &agv_interfaces__srv__detail__acknowledge_error__rosidl_typesupport_introspection_c__AcknowledgeError_service_type_support_handle;
}
