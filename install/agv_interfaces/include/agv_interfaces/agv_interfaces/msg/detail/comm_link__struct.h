// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from agv_interfaces:msg/CommLink.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/comm_link.h"


#ifndef AGV_INTERFACES__MSG__DETAIL__COMM_LINK__STRUCT_H_
#define AGV_INTERFACES__MSG__DETAIL__COMM_LINK__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Constants defined in the message

/// Constant 'STATE_UNKNOWN'.
enum
{
  agv_interfaces__msg__CommLink__STATE_UNKNOWN = 0
};

/// Constant 'STATE_CONNECTED'.
enum
{
  agv_interfaces__msg__CommLink__STATE_CONNECTED = 1
};

/// Constant 'STATE_DEGRADED'.
enum
{
  agv_interfaces__msg__CommLink__STATE_DEGRADED = 2
};

/// Constant 'STATE_DISCONNECTED'.
enum
{
  agv_interfaces__msg__CommLink__STATE_DISCONNECTED = 3
};

// Include directives for member types
// Member 'name'
// Member 'protocol'
// Member 'last_error_code'
// Member 'detail'
#include "rosidl_runtime_c/string.h"

/// Struct defined in msg/CommLink in the package agv_interfaces.
/**
  * Health of ONE communication link (one CAN bus, one OPC UA station, the MQTT broker, the gateway ...).
 */
typedef struct agv_interfaces__msg__CommLink
{
  /// can0, mqtt, opcua:ST_A, gateway
  rosidl_runtime_c__String name;
  /// can | mqtt | opcua | http
  rosidl_runtime_c__String protocol;
  uint8_t state;
  /// seconds since the last frame / message / heartbeat received; -1 = never
  float last_rx_age_s;
  uint64_t rx_count;
  uint64_t tx_count;
  uint64_t error_count;
  /// round trip where it can be measured, -1 otherwise
  float latency_ms;
  /// E0xx of the last error of this link, "" if none
  rosidl_runtime_c__String last_error_code;
  rosidl_runtime_c__String detail;
} agv_interfaces__msg__CommLink;

// Struct for a sequence of agv_interfaces__msg__CommLink.
typedef struct agv_interfaces__msg__CommLink__Sequence
{
  agv_interfaces__msg__CommLink * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} agv_interfaces__msg__CommLink__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // AGV_INTERFACES__MSG__DETAIL__COMM_LINK__STRUCT_H_
