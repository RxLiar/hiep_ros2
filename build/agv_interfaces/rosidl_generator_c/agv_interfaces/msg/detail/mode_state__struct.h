// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from agv_interfaces:msg/ModeState.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/mode_state.h"


#ifndef AGV_INTERFACES__MSG__DETAIL__MODE_STATE__STRUCT_H_
#define AGV_INTERFACES__MSG__DETAIL__MODE_STATE__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Constants defined in the message

/// Constant 'MODE_AUTO'.
enum
{
  agv_interfaces__msg__ModeState__MODE_AUTO = 0
};

/// Constant 'MODE_MANUAL'.
enum
{
  agv_interfaces__msg__ModeState__MODE_MANUAL = 1
};

/// Constant 'MODE_MAINTENANCE'.
enum
{
  agv_interfaces__msg__ModeState__MODE_MAINTENANCE = 2
};

/// Constant 'MODE_FAULT'.
enum
{
  agv_interfaces__msg__ModeState__MODE_FAULT = 3
};

/// Constant 'MODE_ESTOP'.
enum
{
  agv_interfaces__msg__ModeState__MODE_ESTOP = 4
};

/// Constant 'AUTHORITY_NONE'.
enum
{
  agv_interfaces__msg__ModeState__AUTHORITY_NONE = 0
};

/// Constant 'AUTHORITY_LOCAL_HMI'.
enum
{
  agv_interfaces__msg__ModeState__AUTHORITY_LOCAL_HMI = 1
};

/// Constant 'AUTHORITY_ACS_AUTO'.
enum
{
  agv_interfaces__msg__ModeState__AUTHORITY_ACS_AUTO = 2
};

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__struct.h"
// Member 'reason'
// Member 'blocking_errors'
// Member 'authority_owner'
#include "rosidl_runtime_c/string.h"

/// Struct defined in msg/ModeState in the package agv_interfaces.
/**
  * Operating mode & dispatch authority of the robot (owned by mode_manager). Topic /agv/mode, latched.
 */
typedef struct agv_interfaces__msg__ModeState
{
  std_msgs__msg__Header header;
  uint8_t mode;
  uint8_t requested_mode;
  bool transition_allowed;
  rosidl_runtime_c__String reason;
  rosidl_runtime_c__String__Sequence blocking_errors;
  uint8_t dispatch_authority;
  rosidl_runtime_c__String authority_owner;
} agv_interfaces__msg__ModeState;

// Struct for a sequence of agv_interfaces__msg__ModeState.
typedef struct agv_interfaces__msg__ModeState__Sequence
{
  agv_interfaces__msg__ModeState * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} agv_interfaces__msg__ModeState__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // AGV_INTERFACES__MSG__DETAIL__MODE_STATE__STRUCT_H_
