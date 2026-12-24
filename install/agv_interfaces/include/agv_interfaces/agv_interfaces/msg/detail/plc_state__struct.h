// NOLINT: This file starts with a BOM since it contain non-ASCII characters
// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from agv_interfaces:msg/PlcState.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/plc_state.h"


#ifndef AGV_INTERFACES__MSG__DETAIL__PLC_STATE__STRUCT_H_
#define AGV_INTERFACES__MSG__DETAIL__PLC_STATE__STRUCT_H_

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
// Member 'port'
// Member 'firmware'
#include "rosidl_runtime_c/string.h"

/// Struct defined in msg/PlcState in the package agv_interfaces.
/**
  * 4.29.0 - trạng thái đầy đủ của PLC IO Mega2560, một nguồn duy nhất. Phát sau mỗi POLL (20 Hz), 5 Hz khi mất kết nối.
 */
typedef struct agv_interfaces__msg__PlcState
{
  std_msgs__msg__Header header;
  /// có dữ liệu trong 1 s gần nhất
  bool online;
  rosidl_runtime_c__String port;
  rosidl_runtime_c__String firmware;
  uint32_t uptime_ms;
  /// tuổi dữ liệu, -1 = chưa có
  float age_s;
  /// POLL -> ACK, -1 = chưa có
  float rtt_ms;
  uint32_t rx_count;
  uint32_t tx_count;
  uint32_t crc_errors_host;
  uint32_t crc_errors_plc;
  uint32_t nack_count;
  uint32_t retry_count;
  /// lệnh bị bỏ vì quá tuổi / mất cổng
  uint32_t dropped_count;
  /// đầu vào đã lọc rung và hiểu theo nghĩa vận hành
  bool estop;
  bool stop_button;
  bool start_button;
  bool bumper_left;
  bool bumper_right;
  bool charge_contact;
  /// nhấn E-stop nhưng rơ-le không nhả
  bool relay_fault;
  bool horn;
  /// bit 0..7 = cảm biến 1A 1B 2A 2B 3A 3B 4A 4B
  uint8_t sensor_mask;
  uint8_t cargo_mask;
  uint8_t running_mask;
  uint8_t fault_mask;
  /// 0 nghỉ, 1 nhận, 2 trả, 3 lỗi
  uint8_t conveyor_mode[4];
  uint8_t tower_light_mask;
  /// đầu nối trên bo (firmware >= 0.7.0)
  bool raw_valid;
  /// bit n = Xn đang có tín hiệu (opto dẫn)
  uint32_t x_mask;
  /// bit n = Yn đang bật
  uint32_t y_mask;
} agv_interfaces__msg__PlcState;

// Struct for a sequence of agv_interfaces__msg__PlcState.
typedef struct agv_interfaces__msg__PlcState__Sequence
{
  agv_interfaces__msg__PlcState * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} agv_interfaces__msg__PlcState__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // AGV_INTERFACES__MSG__DETAIL__PLC_STATE__STRUCT_H_
