// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from agv_interfaces:msg/CommHealth.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/comm_health.h"


#ifndef AGV_INTERFACES__MSG__DETAIL__COMM_HEALTH__STRUCT_H_
#define AGV_INTERFACES__MSG__DETAIL__COMM_HEALTH__STRUCT_H_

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
// Member 'links'
#include "agv_interfaces/msg/detail/comm_link__struct.h"

/// Struct defined in msg/CommHealth in the package agv_interfaces.
/**
  * All links of the robot. Topic /agv/comm/health, about 1 Hz, reliable + transient_local.
 */
typedef struct agv_interfaces__msg__CommHealth
{
  std_msgs__msg__Header header;
  agv_interfaces__msg__CommLink__Sequence links;
} agv_interfaces__msg__CommHealth;

// Struct for a sequence of agv_interfaces__msg__CommHealth.
typedef struct agv_interfaces__msg__CommHealth__Sequence
{
  agv_interfaces__msg__CommHealth * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} agv_interfaces__msg__CommHealth__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // AGV_INTERFACES__MSG__DETAIL__COMM_HEALTH__STRUCT_H_
