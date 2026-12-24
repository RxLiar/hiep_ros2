// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from agv_interfaces:srv/AcknowledgeError.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/srv/acknowledge_error.h"


#ifndef AGV_INTERFACES__SRV__DETAIL__ACKNOWLEDGE_ERROR__STRUCT_H_
#define AGV_INTERFACES__SRV__DETAIL__ACKNOWLEDGE_ERROR__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'code'
// Member 'operator_name'
#include "rosidl_runtime_c/string.h"

/// Struct defined in srv/AcknowledgeError in the package agv_interfaces.
typedef struct agv_interfaces__srv__AcknowledgeError_Request
{
  rosidl_runtime_c__String code;
  rosidl_runtime_c__String operator_name;
} agv_interfaces__srv__AcknowledgeError_Request;

// Struct for a sequence of agv_interfaces__srv__AcknowledgeError_Request.
typedef struct agv_interfaces__srv__AcknowledgeError_Request__Sequence
{
  agv_interfaces__srv__AcknowledgeError_Request * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} agv_interfaces__srv__AcknowledgeError_Request__Sequence;

// Constants defined in the message

// Include directives for member types
// Member 'reason'
// already included above
// #include "rosidl_runtime_c/string.h"

/// Struct defined in srv/AcknowledgeError in the package agv_interfaces.
typedef struct agv_interfaces__srv__AcknowledgeError_Response
{
  bool accepted;
  rosidl_runtime_c__String reason;
} agv_interfaces__srv__AcknowledgeError_Response;

// Struct for a sequence of agv_interfaces__srv__AcknowledgeError_Response.
typedef struct agv_interfaces__srv__AcknowledgeError_Response__Sequence
{
  agv_interfaces__srv__AcknowledgeError_Response * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} agv_interfaces__srv__AcknowledgeError_Response__Sequence;

// Constants defined in the message

// Include directives for member types
// Member 'info'
#include "service_msgs/msg/detail/service_event_info__struct.h"

// constants for array fields with an upper bound
// request
enum
{
  agv_interfaces__srv__AcknowledgeError_Event__request__MAX_SIZE = 1
};
// response
enum
{
  agv_interfaces__srv__AcknowledgeError_Event__response__MAX_SIZE = 1
};

/// Struct defined in srv/AcknowledgeError in the package agv_interfaces.
typedef struct agv_interfaces__srv__AcknowledgeError_Event
{
  service_msgs__msg__ServiceEventInfo info;
  agv_interfaces__srv__AcknowledgeError_Request__Sequence request;
  agv_interfaces__srv__AcknowledgeError_Response__Sequence response;
} agv_interfaces__srv__AcknowledgeError_Event;

// Struct for a sequence of agv_interfaces__srv__AcknowledgeError_Event.
typedef struct agv_interfaces__srv__AcknowledgeError_Event__Sequence
{
  agv_interfaces__srv__AcknowledgeError_Event * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} agv_interfaces__srv__AcknowledgeError_Event__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // AGV_INTERFACES__SRV__DETAIL__ACKNOWLEDGE_ERROR__STRUCT_H_
