// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from agv_interfaces:msg/MissionState.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/mission_state.h"


#ifndef AGV_INTERFACES__MSG__DETAIL__MISSION_STATE__STRUCT_H_
#define AGV_INTERFACES__MSG__DETAIL__MISSION_STATE__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Constants defined in the message

/// Constant 'STATE_IDLE'.
enum
{
  agv_interfaces__msg__MissionState__STATE_IDLE = 0
};

/// Constant 'STATE_EXECUTING'.
enum
{
  agv_interfaces__msg__MissionState__STATE_EXECUTING = 1
};

/// Constant 'STATE_PAUSED'.
enum
{
  agv_interfaces__msg__MissionState__STATE_PAUSED = 2
};

/// Constant 'STATE_WAITING_TRANSFER'.
enum
{
  agv_interfaces__msg__MissionState__STATE_WAITING_TRANSFER = 3
};

/// Constant 'STATE_CHARGING'.
enum
{
  agv_interfaces__msg__MissionState__STATE_CHARGING = 4
};

/// Constant 'STATE_COMPLETED'.
enum
{
  agv_interfaces__msg__MissionState__STATE_COMPLETED = 5
};

/// Constant 'STATE_FAILED'.
enum
{
  agv_interfaces__msg__MissionState__STATE_FAILED = 6
};

/// Constant 'STATE_CANCELLED'.
enum
{
  agv_interfaces__msg__MissionState__STATE_CANCELLED = 7
};

/// Constant 'STATE_WAITING_CONFIRM'.
enum
{
  agv_interfaces__msg__MissionState__STATE_WAITING_CONFIRM = 8
};

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__struct.h"
// Member 'order_id'
// Member 'order_type'
// Member 'source'
// Member 'current_station'
// Member 'error_code'
// Member 'detail'
#include "rosidl_runtime_c/string.h"

/// Struct defined in msg/MissionState in the package agv_interfaces.
typedef struct agv_interfaces__msg__MissionState
{
  std_msgs__msg__Header header;
  rosidl_runtime_c__String order_id;
  rosidl_runtime_c__String order_type;
  rosidl_runtime_c__String source;
  uint8_t state;
  uint16_t current_step_index;
  uint16_t total_steps;
  rosidl_runtime_c__String current_station;
  float progress_pct;
  rosidl_runtime_c__String error_code;
  rosidl_runtime_c__String detail;
} agv_interfaces__msg__MissionState;

// Struct for a sequence of agv_interfaces__msg__MissionState.
typedef struct agv_interfaces__msg__MissionState__Sequence
{
  agv_interfaces__msg__MissionState * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} agv_interfaces__msg__MissionState__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // AGV_INTERFACES__MSG__DETAIL__MISSION_STATE__STRUCT_H_
