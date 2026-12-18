// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from agv_interfaces:msg/Heartbeat.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/heartbeat.h"


#ifndef AGV_INTERFACES__MSG__DETAIL__HEARTBEAT__STRUCT_H_
#define AGV_INTERFACES__MSG__DETAIL__HEARTBEAT__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Constants defined in the message

/// Constant 'STATE_OK'.
enum
{
  agv_interfaces__msg__Heartbeat__STATE_OK = 0
};

/// Constant 'STATE_DEGRADED'.
enum
{
  agv_interfaces__msg__Heartbeat__STATE_DEGRADED = 1
};

/// Constant 'STATE_FAILING'.
enum
{
  agv_interfaces__msg__Heartbeat__STATE_FAILING = 2
};

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__struct.h"
// Member 'node'
// Member 'detail'
#include "rosidl_runtime_c/string.h"

/// Struct defined in msg/Heartbeat in the package agv_interfaces.
/**
  * Liveness of a critical node. Topic /agv/heartbeat/<node>, best effort, 1-2 Hz.
  * A watchdog (agv_diagnostics) raises E019 when it stops.
 */
typedef struct agv_interfaces__msg__Heartbeat
{
  std_msgs__msg__Header header;
  rosidl_runtime_c__String node;
  uint8_t state;
  rosidl_runtime_c__String detail;
} agv_interfaces__msg__Heartbeat;

// Struct for a sequence of agv_interfaces__msg__Heartbeat.
typedef struct agv_interfaces__msg__Heartbeat__Sequence
{
  agv_interfaces__msg__Heartbeat * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} agv_interfaces__msg__Heartbeat__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // AGV_INTERFACES__MSG__DETAIL__HEARTBEAT__STRUCT_H_
