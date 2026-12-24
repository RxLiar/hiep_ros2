// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from agv_interfaces:msg/PlcIoState.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/plc_io_state.h"


#ifndef AGV_INTERFACES__MSG__DETAIL__PLC_IO_STATE__STRUCT_H_
#define AGV_INTERFACES__MSG__DETAIL__PLC_IO_STATE__STRUCT_H_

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

/// Struct defined in msg/PlcIoState in the package agv_interfaces.
typedef struct agv_interfaces__msg__PlcIoState
{
  std_msgs__msg__Header header;
  bool online;
  bool estop_hw;
  bool start_button;
  bool stop_button;
  bool bumper_left;
  bool bumper_right;
  bool cargo_present;
  uint8_t tower_light_mask;
  uint16_t sensor_mask;
  uint8_t pio_in_mask;
  uint8_t pio_out_mask;
} agv_interfaces__msg__PlcIoState;

// Struct for a sequence of agv_interfaces__msg__PlcIoState.
typedef struct agv_interfaces__msg__PlcIoState__Sequence
{
  agv_interfaces__msg__PlcIoState * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} agv_interfaces__msg__PlcIoState__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // AGV_INTERFACES__MSG__DETAIL__PLC_IO_STATE__STRUCT_H_
