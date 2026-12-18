// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from agv_interfaces:msg/ActiveErrors.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/active_errors.h"


#ifndef AGV_INTERFACES__MSG__DETAIL__ACTIVE_ERRORS__STRUCT_H_
#define AGV_INTERFACES__MSG__DETAIL__ACTIVE_ERRORS__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Constants defined in the message

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__struct.h"
// Member 'errors'
#include "agv_interfaces/msg/detail/error_event__struct.h"

/// Struct defined in msg/ActiveErrors in the package agv_interfaces.
/**
  * Everything that is switched on right now. Latched topic /agv/errors/active.
 */
typedef struct agv_interfaces__msg__ActiveErrors
{
  std_msgs__msg__Header header;
  agv_interfaces__msg__ErrorEvent__Sequence errors;
} agv_interfaces__msg__ActiveErrors;

// Struct for a sequence of agv_interfaces__msg__ActiveErrors.
typedef struct agv_interfaces__msg__ActiveErrors__Sequence
{
  agv_interfaces__msg__ActiveErrors * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} agv_interfaces__msg__ActiveErrors__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // AGV_INTERFACES__MSG__DETAIL__ACTIVE_ERRORS__STRUCT_H_
