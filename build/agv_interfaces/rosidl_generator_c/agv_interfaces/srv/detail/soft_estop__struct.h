// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from agv_interfaces:srv/SoftEstop.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/srv/soft_estop.h"


#ifndef AGV_INTERFACES__SRV__DETAIL__SOFT_ESTOP__STRUCT_H_
#define AGV_INTERFACES__SRV__DETAIL__SOFT_ESTOP__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'requested_by'
#include "rosidl_runtime_c/string.h"

/// Struct defined in srv/SoftEstop in the package agv_interfaces.
typedef struct agv_interfaces__srv__SoftEstop_Request
{
  bool engage;
  /// "operator:<name>" | "engineer:<name>" | "local:<button>"
  rosidl_runtime_c__String requested_by;
} agv_interfaces__srv__SoftEstop_Request;

// Struct for a sequence of agv_interfaces__srv__SoftEstop_Request.
typedef struct agv_interfaces__srv__SoftEstop_Request__Sequence
{
  agv_interfaces__srv__SoftEstop_Request * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} agv_interfaces__srv__SoftEstop_Request__Sequence;

// Constants defined in the message

// Include directives for member types
// Member 'reason'
// already included above
// #include "rosidl_runtime_c/string.h"

/// Struct defined in srv/SoftEstop in the package agv_interfaces.
typedef struct agv_interfaces__srv__SoftEstop_Response
{
  bool accepted;
  rosidl_runtime_c__String reason;
} agv_interfaces__srv__SoftEstop_Response;

// Struct for a sequence of agv_interfaces__srv__SoftEstop_Response.
typedef struct agv_interfaces__srv__SoftEstop_Response__Sequence
{
  agv_interfaces__srv__SoftEstop_Response * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} agv_interfaces__srv__SoftEstop_Response__Sequence;

// Constants defined in the message

// Include directives for member types
// Member 'info'
#include "service_msgs/msg/detail/service_event_info__struct.h"

// constants for array fields with an upper bound
// request
enum
{
  agv_interfaces__srv__SoftEstop_Event__request__MAX_SIZE = 1
};
// response
enum
{
  agv_interfaces__srv__SoftEstop_Event__response__MAX_SIZE = 1
};

/// Struct defined in srv/SoftEstop in the package agv_interfaces.
typedef struct agv_interfaces__srv__SoftEstop_Event
{
  service_msgs__msg__ServiceEventInfo info;
  agv_interfaces__srv__SoftEstop_Request__Sequence request;
  agv_interfaces__srv__SoftEstop_Response__Sequence response;
} agv_interfaces__srv__SoftEstop_Event;

// Struct for a sequence of agv_interfaces__srv__SoftEstop_Event.
typedef struct agv_interfaces__srv__SoftEstop_Event__Sequence
{
  agv_interfaces__srv__SoftEstop_Event * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} agv_interfaces__srv__SoftEstop_Event__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // AGV_INTERFACES__SRV__DETAIL__SOFT_ESTOP__STRUCT_H_
