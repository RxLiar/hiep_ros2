// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from agv_interfaces:msg/ErrorEvent.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/error_event.h"


#ifndef AGV_INTERFACES__MSG__DETAIL__ERROR_EVENT__STRUCT_H_
#define AGV_INTERFACES__MSG__DETAIL__ERROR_EVENT__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Constants defined in the message

/// Constant 'CLASS_WARNING'.
/**
  * keeps running, must be recorded
 */
enum
{
  agv_interfaces__msg__ErrorEvent__CLASS_WARNING = 0
};

/// Constant 'CLASS_STOP'.
/**
  * motion stopped; clears itself or needs a reset
 */
enum
{
  agv_interfaces__msg__ErrorEvent__CLASS_STOP = 1
};

/// Constant 'CLASS_SAFETY'.
/**
  * stopped and latched; cleared only by an authorised acknowledgement
 */
enum
{
  agv_interfaces__msg__ErrorEvent__CLASS_SAFETY = 2
};

/// Constant 'STATE_RAISED'.
enum
{
  agv_interfaces__msg__ErrorEvent__STATE_RAISED = 0
};

/// Constant 'STATE_CLEARED'.
/**
  * the condition ended and no acknowledgement was needed
 */
enum
{
  agv_interfaces__msg__ErrorEvent__STATE_CLEARED = 1
};

/// Constant 'STATE_ACKNOWLEDGED'.
/**
  * an operator cleared a latched error
 */
enum
{
  agv_interfaces__msg__ErrorEvent__STATE_ACKNOWLEDGED = 2
};

/// Constant 'STATE_WAITING_ACK'.
/**
  * the condition ended but the error stays active until it is acknowledged
 */
enum
{
  agv_interfaces__msg__ErrorEvent__STATE_WAITING_ACK = 3
};

/// Constant 'BLOCKS_AUTO'.
/**
  * bit mask of the modes this error forbids (while active)
 */
enum
{
  agv_interfaces__msg__ErrorEvent__BLOCKS_AUTO = 1
};

/// Constant 'BLOCKS_MANUAL'.
enum
{
  agv_interfaces__msg__ErrorEvent__BLOCKS_MANUAL = 2
};

// Include directives for member types
// Member 'stamp'
#include "builtin_interfaces/msg/detail/time__struct.h"
// Member 'code'
// Member 'source'
// Member 'detail'
// Member 'trace_id'
// Member 'config_hash'
#include "rosidl_runtime_c/string.h"

/// Struct defined in msg/ErrorEvent in the package agv_interfaces.
/**
  * One change of one error (raised / cleared / acknowledged). The catalog (error_catalog.yaml) gives
  * the text, cause and fix for every code; the message only carries the code and the context.
 */
typedef struct agv_interfaces__msg__ErrorEvent
{
  builtin_interfaces__msg__Time stamp;
  /// E001 ...
  rosidl_runtime_c__String code;
  uint8_t error_class;
  uint8_t state;
  /// BLOCKS_* bit mask, effective now (an escalated warning blocks more)
  uint8_t blocks;
  /// node or adapter that detected it
  rosidl_runtime_c__String source;
  /// free text for the log, not translated
  rosidl_runtime_c__String detail;
  /// mission / order the robot was working on, "" if none
  rosidl_runtime_c__String trace_id;
  rosidl_runtime_c__String config_hash;
  /// how many times this code was raised since boot
  uint32_t occurrences;
} agv_interfaces__msg__ErrorEvent;

// Struct for a sequence of agv_interfaces__msg__ErrorEvent.
typedef struct agv_interfaces__msg__ErrorEvent__Sequence
{
  agv_interfaces__msg__ErrorEvent * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} agv_interfaces__msg__ErrorEvent__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // AGV_INTERFACES__MSG__DETAIL__ERROR_EVENT__STRUCT_H_
