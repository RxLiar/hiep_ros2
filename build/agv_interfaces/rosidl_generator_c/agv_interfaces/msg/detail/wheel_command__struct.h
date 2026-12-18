// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from agv_interfaces:msg/WheelCommand.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/wheel_command.h"


#ifndef AGV_INTERFACES__MSG__DETAIL__WHEEL_COMMAND__STRUCT_H_
#define AGV_INTERFACES__MSG__DETAIL__WHEEL_COMMAND__STRUCT_H_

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

/// Struct defined in msg/WheelCommand in the package agv_interfaces.
/**
  * Wheel speed request from agv_control/velocity_controller to the motor adapter (agv_comm_can ...).
  * The adapter knows nothing about cmd_vel or kinematics.
 */
typedef struct agv_interfaces__msg__WheelCommand
{
  std_msgs__msg__Header header;
  double left_rad_s;
  double right_rad_s;
  /// false = release / brake as the driver defines it
  bool enable;
} agv_interfaces__msg__WheelCommand;

// Struct for a sequence of agv_interfaces__msg__WheelCommand.
typedef struct agv_interfaces__msg__WheelCommand__Sequence
{
  agv_interfaces__msg__WheelCommand * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} agv_interfaces__msg__WheelCommand__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // AGV_INTERFACES__MSG__DETAIL__WHEEL_COMMAND__STRUCT_H_
