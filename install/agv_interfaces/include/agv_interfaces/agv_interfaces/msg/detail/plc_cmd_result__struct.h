// NOLINT: This file starts with a BOM since it contain non-ASCII characters
// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from agv_interfaces:msg/PlcCmdResult.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/plc_cmd_result.h"


#ifndef AGV_INTERFACES__MSG__DETAIL__PLC_CMD_RESULT__STRUCT_H_
#define AGV_INTERFACES__MSG__DETAIL__PLC_CMD_RESULT__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Constants defined in the message

// Include directives for member types
// Member 'stamp'
#include "builtin_interfaces/msg/detail/time__struct.h"
// Member 'command'
// Member 'description'
// Member 'reason'
#include "rosidl_runtime_c/string.h"

/// Struct defined in msg/PlcCmdResult in the package agv_interfaces.
/**
  * 4.29.0 - kết quả từng lệnh gửi PLC
 */
typedef struct agv_interfaces__msg__PlcCmdResult
{
  builtin_interfaces__msg__Time stamp;
  /// CV | LED | HORN | AUX | FORK | STOPALL
  rosidl_runtime_c__String command;
  rosidl_runtime_c__String description;
  bool ok;
  /// rỗng nếu ok; SAFETY_ACTIVE, DESTINATION_OCCUPIED, LINK_LOST, EXPIRED, NO_REPLY...
  rosidl_runtime_c__String reason;
  /// từ lúc nhận lệnh tới lúc có kết quả
  float latency_ms;
} agv_interfaces__msg__PlcCmdResult;

// Struct for a sequence of agv_interfaces__msg__PlcCmdResult.
typedef struct agv_interfaces__msg__PlcCmdResult__Sequence
{
  agv_interfaces__msg__PlcCmdResult * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} agv_interfaces__msg__PlcCmdResult__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // AGV_INTERFACES__MSG__DETAIL__PLC_CMD_RESULT__STRUCT_H_
