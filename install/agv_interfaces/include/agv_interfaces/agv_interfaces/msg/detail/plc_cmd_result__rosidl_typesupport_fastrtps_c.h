// generated from rosidl_typesupport_fastrtps_c/resource/idl__rosidl_typesupport_fastrtps_c.h.em
// with input from agv_interfaces:msg/PlcCmdResult.idl
// generated code does not contain a copyright notice
#ifndef AGV_INTERFACES__MSG__DETAIL__PLC_CMD_RESULT__ROSIDL_TYPESUPPORT_FASTRTPS_C_H_
#define AGV_INTERFACES__MSG__DETAIL__PLC_CMD_RESULT__ROSIDL_TYPESUPPORT_FASTRTPS_C_H_


#include <stddef.h>
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rosidl_typesupport_interface/macros.h"
#include "agv_interfaces/msg/rosidl_typesupport_fastrtps_c__visibility_control.h"
#include "agv_interfaces/msg/detail/plc_cmd_result__struct.h"
#include "fastcdr/Cdr.h"

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_agv_interfaces
bool cdr_serialize_agv_interfaces__msg__PlcCmdResult(
  const agv_interfaces__msg__PlcCmdResult * ros_message,
  eprosima::fastcdr::Cdr & cdr);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_agv_interfaces
bool cdr_deserialize_agv_interfaces__msg__PlcCmdResult(
  eprosima::fastcdr::Cdr &,
  agv_interfaces__msg__PlcCmdResult * ros_message);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_agv_interfaces
size_t get_serialized_size_agv_interfaces__msg__PlcCmdResult(
  const void * untyped_ros_message,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_agv_interfaces
size_t max_serialized_size_agv_interfaces__msg__PlcCmdResult(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_agv_interfaces
bool cdr_serialize_key_agv_interfaces__msg__PlcCmdResult(
  const agv_interfaces__msg__PlcCmdResult * ros_message,
  eprosima::fastcdr::Cdr & cdr);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_agv_interfaces
size_t get_serialized_size_key_agv_interfaces__msg__PlcCmdResult(
  const void * untyped_ros_message,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_agv_interfaces
size_t max_serialized_size_key_agv_interfaces__msg__PlcCmdResult(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_agv_interfaces
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, agv_interfaces, msg, PlcCmdResult)();

#ifdef __cplusplus
}
#endif

#endif  // AGV_INTERFACES__MSG__DETAIL__PLC_CMD_RESULT__ROSIDL_TYPESUPPORT_FASTRTPS_C_H_
