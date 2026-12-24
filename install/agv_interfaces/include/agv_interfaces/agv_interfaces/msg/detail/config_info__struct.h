// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from agv_interfaces:msg/ConfigInfo.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/config_info.h"


#ifndef AGV_INTERFACES__MSG__DETAIL__CONFIG_INFO__STRUCT_H_
#define AGV_INTERFACES__MSG__DETAIL__CONFIG_INFO__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Constants defined in the message

// Include directives for member types
// Member 'loaded_at'
#include "builtin_interfaces/msg/detail/time__struct.h"
// Member 'schema_version'
// Member 'model'
// Member 'robot_name'
// Member 'config_version'
// Member 'config_hash'
// Member 'warnings'
#include "rosidl_runtime_c/string.h"

/// Struct defined in msg/ConfigInfo in the package agv_interfaces.
/**
  * Which configuration is this robot running?  Published once by agv_config/config_info_node
  * (QoS: reliable + transient_local, depth 1) so any node, the gateway and the ACS can read it late.
 */
typedef struct agv_interfaces__msg__ConfigInfo
{
  builtin_interfaces__msg__Time loaded_at;
  /// layout of agv_config.yaml, e.g. "1"
  rosidl_runtime_c__String schema_version;
  /// product line, e.g. BUSAN_AMR
  rosidl_runtime_c__String model;
  /// e.g. BUSAN_AMR_01
  rosidl_runtime_c__String robot_name;
  /// semver written in the config, e.g. 0.1.0
  rosidl_runtime_c__String config_version;
  /// sha256 (hex) of the resolved configuration: same hash = same behaviour
  rosidl_runtime_c__String config_hash;
  /// false when the files on disk no longer match the generated outputs
  bool sources_verified;
  /// non-fatal findings of the validator
  rosidl_runtime_c__String__Sequence warnings;
} agv_interfaces__msg__ConfigInfo;

// Struct for a sequence of agv_interfaces__msg__ConfigInfo.
typedef struct agv_interfaces__msg__ConfigInfo__Sequence
{
  agv_interfaces__msg__ConfigInfo * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} agv_interfaces__msg__ConfigInfo__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // AGV_INTERFACES__MSG__DETAIL__CONFIG_INFO__STRUCT_H_
