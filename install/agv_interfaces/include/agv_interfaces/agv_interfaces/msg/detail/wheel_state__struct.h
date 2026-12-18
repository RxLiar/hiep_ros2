// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from agv_interfaces:msg/WheelState.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/wheel_state.h"


#ifndef AGV_INTERFACES__MSG__DETAIL__WHEEL_STATE__STRUCT_H_
#define AGV_INTERFACES__MSG__DETAIL__WHEEL_STATE__STRUCT_H_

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

/// Struct defined in msg/WheelState in the package agv_interfaces.
/**
  * Feedback of both drive wheels from the motor adapter.
 */
typedef struct agv_interfaces__msg__WheelState
{
  std_msgs__msg__Header header;
  double left_position_rad;
  double right_position_rad;
  double left_velocity_rad_s;
  double right_velocity_rad_s;
  float left_current_a;
  float right_current_a;
  float left_temperature_c;
  float right_temperature_c;
  /// raw driver fault word, 0 = none
  uint16_t left_fault_code;
  uint16_t right_fault_code;
  bool enabled;
} agv_interfaces__msg__WheelState;

// Struct for a sequence of agv_interfaces__msg__WheelState.
typedef struct agv_interfaces__msg__WheelState__Sequence
{
  agv_interfaces__msg__WheelState * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} agv_interfaces__msg__WheelState__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // AGV_INTERFACES__MSG__DETAIL__WHEEL_STATE__STRUCT_H_
