// NOLINT: This file starts with a BOM since it contain non-ASCII characters
// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from agv_interfaces:msg/BmsState.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/bms_state.h"


#ifndef AGV_INTERFACES__MSG__DETAIL__BMS_STATE__STRUCT_H_
#define AGV_INTERFACES__MSG__DETAIL__BMS_STATE__STRUCT_H_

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
// Member 'transport'
// Member 'detail'
// Member 'part_number'
#include "rosidl_runtime_c/string.h"

/// Struct defined in msg/BmsState in the package agv_interfaces.
/**
  * 4.30.0 - số liệu đầy đủ của pin (BMU). Số chưa biết: float = NaN, int = -1, chuỗi rỗng.
 */
typedef struct agv_interfaces__msg__BmsState
{
  std_msgs__msg__Header header;
  /// có điện áp, dòng, SOC mới trong rx_timeout_s
  bool online;
  /// can | serial | sim
  rosidl_runtime_c__String transport;
  /// lý do khi mất liên lạc (tiếng Việt, cho kỹ sư)
  rosidl_runtime_c__String detail;
  /// tuổi số liệu chính, -1 = chưa có
  float age_s;
  uint32_t rx_count;
  uint32_t tx_count;
  uint32_t error_count;
  float voltage_v;
  /// dương = sạc, âm = xả
  float current_a;
  float temperature_c;
  int16_t soc_pct;
  int16_t soh_pct;
  float remaining_ah;
  float remaining_wh;
  int32_t time_to_full_min;
  int32_t time_to_empty_min;
  int32_t cycles;
  bool charging;
  /// bit 0 quá áp, 1 thấp áp, 2 quá dòng sạc, 3 quá dòng xả, 4 nóng, 5 lạnh, 6 lỗi BMU, 7 lỗi quạt
  uint16_t status_bits;
  rosidl_runtime_c__String part_number;
  int16_t cells;
  int16_t fw_version;
} agv_interfaces__msg__BmsState;

// Struct for a sequence of agv_interfaces__msg__BmsState.
typedef struct agv_interfaces__msg__BmsState__Sequence
{
  agv_interfaces__msg__BmsState * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} agv_interfaces__msg__BmsState__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // AGV_INTERFACES__MSG__DETAIL__BMS_STATE__STRUCT_H_
