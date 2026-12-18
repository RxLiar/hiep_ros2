// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from agv_interfaces:msg/PioState.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/pio_state.h"


#ifndef AGV_INTERFACES__MSG__DETAIL__PIO_STATE__STRUCT_H_
#define AGV_INTERFACES__MSG__DETAIL__PIO_STATE__STRUCT_H_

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
// Member 'station_id'
// Member 'detail'
#include "rosidl_runtime_c/string.h"

/// Struct defined in msg/PioState in the package agv_interfaces.
typedef struct agv_interfaces__msg__PioState
{
  std_msgs__msg__Header header;
  rosidl_runtime_c__String station_id;
  bool valid;
  bool es_ok;
  bool ho_avbl;
  bool l_req;
  bool u_req;
  bool ready;
  bool tr_req;
  bool busy;
  bool compt;
  rosidl_runtime_c__String detail;
} agv_interfaces__msg__PioState;

// Struct for a sequence of agv_interfaces__msg__PioState.
typedef struct agv_interfaces__msg__PioState__Sequence
{
  agv_interfaces__msg__PioState * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} agv_interfaces__msg__PioState__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // AGV_INTERFACES__MSG__DETAIL__PIO_STATE__STRUCT_H_
