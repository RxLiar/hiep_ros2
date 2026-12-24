// generated from rosidl_typesupport_fastrtps_c/resource/idl__type_support_c.cpp.em
// with input from agv_interfaces:msg/PlcState.idl
// generated code does not contain a copyright notice
#include "agv_interfaces/msg/detail/plc_state__rosidl_typesupport_fastrtps_c.h"


#include <cassert>
#include <cstddef>
#include <limits>
#include <string>
#include "rosidl_typesupport_fastrtps_c/identifier.h"
#include "rosidl_typesupport_fastrtps_c/serialization_helpers.hpp"
#include "rosidl_typesupport_fastrtps_c/wstring_conversion.hpp"
#include "rosidl_typesupport_fastrtps_cpp/message_type_support.h"
#include "agv_interfaces/msg/rosidl_typesupport_fastrtps_c__visibility_control.h"
#include "agv_interfaces/msg/detail/plc_state__struct.h"
#include "agv_interfaces/msg/detail/plc_state__functions.h"
#include "fastcdr/Cdr.h"

#ifndef _WIN32
# pragma GCC diagnostic push
# pragma GCC diagnostic ignored "-Wunused-parameter"
# ifdef __clang__
#  pragma clang diagnostic ignored "-Wdeprecated-register"
#  pragma clang diagnostic ignored "-Wreturn-type-c-linkage"
# endif
#endif
#ifndef _WIN32
# pragma GCC diagnostic pop
#endif

// includes and forward declarations of message dependencies and their conversion functions

#if defined(__cplusplus)
extern "C"
{
#endif

#include "rosidl_runtime_c/string.h"  // firmware, port
#include "rosidl_runtime_c/string_functions.h"  // firmware, port
#include "std_msgs/msg/detail/header__functions.h"  // header

// forward declare type support functions

ROSIDL_TYPESUPPORT_FASTRTPS_C_IMPORT_agv_interfaces
bool cdr_serialize_std_msgs__msg__Header(
  const std_msgs__msg__Header * ros_message,
  eprosima::fastcdr::Cdr & cdr);

ROSIDL_TYPESUPPORT_FASTRTPS_C_IMPORT_agv_interfaces
bool cdr_deserialize_std_msgs__msg__Header(
  eprosima::fastcdr::Cdr & cdr,
  std_msgs__msg__Header * ros_message);

ROSIDL_TYPESUPPORT_FASTRTPS_C_IMPORT_agv_interfaces
size_t get_serialized_size_std_msgs__msg__Header(
  const void * untyped_ros_message,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_IMPORT_agv_interfaces
size_t max_serialized_size_std_msgs__msg__Header(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_IMPORT_agv_interfaces
bool cdr_serialize_key_std_msgs__msg__Header(
  const std_msgs__msg__Header * ros_message,
  eprosima::fastcdr::Cdr & cdr);

ROSIDL_TYPESUPPORT_FASTRTPS_C_IMPORT_agv_interfaces
size_t get_serialized_size_key_std_msgs__msg__Header(
  const void * untyped_ros_message,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_IMPORT_agv_interfaces
size_t max_serialized_size_key_std_msgs__msg__Header(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_IMPORT_agv_interfaces
const rosidl_message_type_support_t *
  ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, std_msgs, msg, Header)();


using _PlcState__ros_msg_type = agv_interfaces__msg__PlcState;


ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_agv_interfaces
bool cdr_serialize_agv_interfaces__msg__PlcState(
  const agv_interfaces__msg__PlcState * ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  // Field name: header
  {
    cdr_serialize_std_msgs__msg__Header(
      &ros_message->header, cdr);
  }

  // Field name: online
  {
    cdr << (ros_message->online ? true : false);
  }

  // Field name: port
  {
    const rosidl_runtime_c__String * str = &ros_message->port;
    if (str->capacity == 0 || str->capacity <= str->size) {
      fprintf(stderr, "string capacity not greater than size\n");
      return false;
    }
    if (str->data[str->size] != '\0') {
      fprintf(stderr, "string not null-terminated\n");
      return false;
    }
    cdr << str->data;
  }

  // Field name: firmware
  {
    const rosidl_runtime_c__String * str = &ros_message->firmware;
    if (str->capacity == 0 || str->capacity <= str->size) {
      fprintf(stderr, "string capacity not greater than size\n");
      return false;
    }
    if (str->data[str->size] != '\0') {
      fprintf(stderr, "string not null-terminated\n");
      return false;
    }
    cdr << str->data;
  }

  // Field name: uptime_ms
  {
    cdr << ros_message->uptime_ms;
  }

  // Field name: age_s
  {
    cdr << ros_message->age_s;
  }

  // Field name: rtt_ms
  {
    cdr << ros_message->rtt_ms;
  }

  // Field name: rx_count
  {
    cdr << ros_message->rx_count;
  }

  // Field name: tx_count
  {
    cdr << ros_message->tx_count;
  }

  // Field name: crc_errors_host
  {
    cdr << ros_message->crc_errors_host;
  }

  // Field name: crc_errors_plc
  {
    cdr << ros_message->crc_errors_plc;
  }

  // Field name: nack_count
  {
    cdr << ros_message->nack_count;
  }

  // Field name: retry_count
  {
    cdr << ros_message->retry_count;
  }

  // Field name: dropped_count
  {
    cdr << ros_message->dropped_count;
  }

  // Field name: estop
  {
    cdr << (ros_message->estop ? true : false);
  }

  // Field name: stop_button
  {
    cdr << (ros_message->stop_button ? true : false);
  }

  // Field name: start_button
  {
    cdr << (ros_message->start_button ? true : false);
  }

  // Field name: bumper_left
  {
    cdr << (ros_message->bumper_left ? true : false);
  }

  // Field name: bumper_right
  {
    cdr << (ros_message->bumper_right ? true : false);
  }

  // Field name: charge_contact
  {
    cdr << (ros_message->charge_contact ? true : false);
  }

  // Field name: relay_fault
  {
    cdr << (ros_message->relay_fault ? true : false);
  }

  // Field name: horn
  {
    cdr << (ros_message->horn ? true : false);
  }

  // Field name: sensor_mask
  {
    cdr << ros_message->sensor_mask;
  }

  // Field name: cargo_mask
  {
    cdr << ros_message->cargo_mask;
  }

  // Field name: running_mask
  {
    cdr << ros_message->running_mask;
  }

  // Field name: fault_mask
  {
    cdr << ros_message->fault_mask;
  }

  // Field name: conveyor_mode
  {
    size_t size = 4;
    auto array_ptr = ros_message->conveyor_mode;
    cdr.serialize_array(array_ptr, size);
  }

  // Field name: tower_light_mask
  {
    cdr << ros_message->tower_light_mask;
  }

  // Field name: raw_valid
  {
    cdr << (ros_message->raw_valid ? true : false);
  }

  // Field name: x_mask
  {
    cdr << ros_message->x_mask;
  }

  // Field name: y_mask
  {
    cdr << ros_message->y_mask;
  }

  return true;
}

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_agv_interfaces
bool cdr_deserialize_agv_interfaces__msg__PlcState(
  eprosima::fastcdr::Cdr & cdr,
  agv_interfaces__msg__PlcState * ros_message)
{
  // Field name: header
  {
    cdr_deserialize_std_msgs__msg__Header(cdr, &ros_message->header);
  }

  // Field name: online
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message->online = tmp ? true : false;
  }

  // Field name: port
  {
    std::string tmp;
    cdr >> tmp;
    if (!ros_message->port.data) {
      rosidl_runtime_c__String__init(&ros_message->port);
    }
    bool succeeded = rosidl_runtime_c__String__assign(
      &ros_message->port,
      tmp.c_str());
    if (!succeeded) {
      fprintf(stderr, "failed to assign string into field 'port'\n");
      return false;
    }
  }

  // Field name: firmware
  {
    std::string tmp;
    cdr >> tmp;
    if (!ros_message->firmware.data) {
      rosidl_runtime_c__String__init(&ros_message->firmware);
    }
    bool succeeded = rosidl_runtime_c__String__assign(
      &ros_message->firmware,
      tmp.c_str());
    if (!succeeded) {
      fprintf(stderr, "failed to assign string into field 'firmware'\n");
      return false;
    }
  }

  // Field name: uptime_ms
  {
    cdr >> ros_message->uptime_ms;
  }

  // Field name: age_s
  {
    cdr >> ros_message->age_s;
  }

  // Field name: rtt_ms
  {
    cdr >> ros_message->rtt_ms;
  }

  // Field name: rx_count
  {
    cdr >> ros_message->rx_count;
  }

  // Field name: tx_count
  {
    cdr >> ros_message->tx_count;
  }

  // Field name: crc_errors_host
  {
    cdr >> ros_message->crc_errors_host;
  }

  // Field name: crc_errors_plc
  {
    cdr >> ros_message->crc_errors_plc;
  }

  // Field name: nack_count
  {
    cdr >> ros_message->nack_count;
  }

  // Field name: retry_count
  {
    cdr >> ros_message->retry_count;
  }

  // Field name: dropped_count
  {
    cdr >> ros_message->dropped_count;
  }

  // Field name: estop
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message->estop = tmp ? true : false;
  }

  // Field name: stop_button
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message->stop_button = tmp ? true : false;
  }

  // Field name: start_button
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message->start_button = tmp ? true : false;
  }

  // Field name: bumper_left
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message->bumper_left = tmp ? true : false;
  }

  // Field name: bumper_right
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message->bumper_right = tmp ? true : false;
  }

  // Field name: charge_contact
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message->charge_contact = tmp ? true : false;
  }

  // Field name: relay_fault
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message->relay_fault = tmp ? true : false;
  }

  // Field name: horn
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message->horn = tmp ? true : false;
  }

  // Field name: sensor_mask
  {
    cdr >> ros_message->sensor_mask;
  }

  // Field name: cargo_mask
  {
    cdr >> ros_message->cargo_mask;
  }

  // Field name: running_mask
  {
    cdr >> ros_message->running_mask;
  }

  // Field name: fault_mask
  {
    cdr >> ros_message->fault_mask;
  }

  // Field name: conveyor_mode
  {
    size_t size = 4;
    auto array_ptr = ros_message->conveyor_mode;
    cdr.deserialize_array(array_ptr, size);
  }

  // Field name: tower_light_mask
  {
    cdr >> ros_message->tower_light_mask;
  }

  // Field name: raw_valid
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message->raw_valid = tmp ? true : false;
  }

  // Field name: x_mask
  {
    cdr >> ros_message->x_mask;
  }

  // Field name: y_mask
  {
    cdr >> ros_message->y_mask;
  }

  return true;
}  // NOLINT(readability/fn_size)


ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_agv_interfaces
size_t get_serialized_size_agv_interfaces__msg__PlcState(
  const void * untyped_ros_message,
  size_t current_alignment)
{
  const _PlcState__ros_msg_type * ros_message = static_cast<const _PlcState__ros_msg_type *>(untyped_ros_message);
  (void)ros_message;
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  (void)padding;
  (void)wchar_size;

  // Field name: header
  current_alignment += get_serialized_size_std_msgs__msg__Header(
    &(ros_message->header), current_alignment);

  // Field name: online
  {
    size_t item_size = sizeof(ros_message->online);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: port
  current_alignment += padding +
    eprosima::fastcdr::Cdr::alignment(current_alignment, padding) +
    (ros_message->port.size + 1);

  // Field name: firmware
  current_alignment += padding +
    eprosima::fastcdr::Cdr::alignment(current_alignment, padding) +
    (ros_message->firmware.size + 1);

  // Field name: uptime_ms
  {
    size_t item_size = sizeof(ros_message->uptime_ms);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: age_s
  {
    size_t item_size = sizeof(ros_message->age_s);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: rtt_ms
  {
    size_t item_size = sizeof(ros_message->rtt_ms);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: rx_count
  {
    size_t item_size = sizeof(ros_message->rx_count);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: tx_count
  {
    size_t item_size = sizeof(ros_message->tx_count);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: crc_errors_host
  {
    size_t item_size = sizeof(ros_message->crc_errors_host);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: crc_errors_plc
  {
    size_t item_size = sizeof(ros_message->crc_errors_plc);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: nack_count
  {
    size_t item_size = sizeof(ros_message->nack_count);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: retry_count
  {
    size_t item_size = sizeof(ros_message->retry_count);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: dropped_count
  {
    size_t item_size = sizeof(ros_message->dropped_count);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: estop
  {
    size_t item_size = sizeof(ros_message->estop);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: stop_button
  {
    size_t item_size = sizeof(ros_message->stop_button);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: start_button
  {
    size_t item_size = sizeof(ros_message->start_button);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: bumper_left
  {
    size_t item_size = sizeof(ros_message->bumper_left);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: bumper_right
  {
    size_t item_size = sizeof(ros_message->bumper_right);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: charge_contact
  {
    size_t item_size = sizeof(ros_message->charge_contact);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: relay_fault
  {
    size_t item_size = sizeof(ros_message->relay_fault);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: horn
  {
    size_t item_size = sizeof(ros_message->horn);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: sensor_mask
  {
    size_t item_size = sizeof(ros_message->sensor_mask);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: cargo_mask
  {
    size_t item_size = sizeof(ros_message->cargo_mask);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: running_mask
  {
    size_t item_size = sizeof(ros_message->running_mask);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: fault_mask
  {
    size_t item_size = sizeof(ros_message->fault_mask);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: conveyor_mode
  {
    size_t array_size = 4;
    auto array_ptr = ros_message->conveyor_mode;
    (void)array_ptr;
    size_t item_size = sizeof(array_ptr[0]);
    current_alignment += array_size * item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: tower_light_mask
  {
    size_t item_size = sizeof(ros_message->tower_light_mask);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: raw_valid
  {
    size_t item_size = sizeof(ros_message->raw_valid);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: x_mask
  {
    size_t item_size = sizeof(ros_message->x_mask);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: y_mask
  {
    size_t item_size = sizeof(ros_message->y_mask);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  return current_alignment - initial_alignment;
}


ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_agv_interfaces
size_t max_serialized_size_agv_interfaces__msg__PlcState(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment)
{
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  size_t last_member_size = 0;
  (void)last_member_size;
  (void)padding;
  (void)wchar_size;

  full_bounded = true;
  is_plain = true;

  // Field name: header
  {
    size_t array_size = 1;
    last_member_size = 0;
    for (size_t index = 0; index < array_size; ++index) {
      bool inner_full_bounded;
      bool inner_is_plain;
      size_t inner_size;
      inner_size =
        max_serialized_size_std_msgs__msg__Header(
        inner_full_bounded, inner_is_plain, current_alignment);
      last_member_size += inner_size;
      current_alignment += inner_size;
      full_bounded &= inner_full_bounded;
      is_plain &= inner_is_plain;
    }
  }

  // Field name: online
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Field name: port
  {
    size_t array_size = 1;
    full_bounded = false;
    is_plain = false;
    for (size_t index = 0; index < array_size; ++index) {
      current_alignment += padding +
        eprosima::fastcdr::Cdr::alignment(current_alignment, padding) +
        1;
    }
  }

  // Field name: firmware
  {
    size_t array_size = 1;
    full_bounded = false;
    is_plain = false;
    for (size_t index = 0; index < array_size; ++index) {
      current_alignment += padding +
        eprosima::fastcdr::Cdr::alignment(current_alignment, padding) +
        1;
    }
  }

  // Field name: uptime_ms
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }

  // Field name: age_s
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }

  // Field name: rtt_ms
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }

  // Field name: rx_count
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }

  // Field name: tx_count
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }

  // Field name: crc_errors_host
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }

  // Field name: crc_errors_plc
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }

  // Field name: nack_count
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }

  // Field name: retry_count
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }

  // Field name: dropped_count
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }

  // Field name: estop
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Field name: stop_button
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Field name: start_button
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Field name: bumper_left
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Field name: bumper_right
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Field name: charge_contact
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Field name: relay_fault
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Field name: horn
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Field name: sensor_mask
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Field name: cargo_mask
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Field name: running_mask
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Field name: fault_mask
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Field name: conveyor_mode
  {
    size_t array_size = 4;
    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Field name: tower_light_mask
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Field name: raw_valid
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Field name: x_mask
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }

  // Field name: y_mask
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }


  size_t ret_val = current_alignment - initial_alignment;
  if (is_plain) {
    // All members are plain, and type is not empty.
    // We still need to check that the in-memory alignment
    // is the same as the CDR mandated alignment.
    using DataType = agv_interfaces__msg__PlcState;
    is_plain =
      (
      offsetof(DataType, y_mask) +
      last_member_size
      ) == ret_val;
  }
  return ret_val;
}

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_agv_interfaces
bool cdr_serialize_key_agv_interfaces__msg__PlcState(
  const agv_interfaces__msg__PlcState * ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  // Field name: header
  {
    cdr_serialize_key_std_msgs__msg__Header(
      &ros_message->header, cdr);
  }

  // Field name: online
  {
    cdr << (ros_message->online ? true : false);
  }

  // Field name: port
  {
    const rosidl_runtime_c__String * str = &ros_message->port;
    if (str->capacity == 0 || str->capacity <= str->size) {
      fprintf(stderr, "string capacity not greater than size\n");
      return false;
    }
    if (str->data[str->size] != '\0') {
      fprintf(stderr, "string not null-terminated\n");
      return false;
    }
    cdr << str->data;
  }

  // Field name: firmware
  {
    const rosidl_runtime_c__String * str = &ros_message->firmware;
    if (str->capacity == 0 || str->capacity <= str->size) {
      fprintf(stderr, "string capacity not greater than size\n");
      return false;
    }
    if (str->data[str->size] != '\0') {
      fprintf(stderr, "string not null-terminated\n");
      return false;
    }
    cdr << str->data;
  }

  // Field name: uptime_ms
  {
    cdr << ros_message->uptime_ms;
  }

  // Field name: age_s
  {
    cdr << ros_message->age_s;
  }

  // Field name: rtt_ms
  {
    cdr << ros_message->rtt_ms;
  }

  // Field name: rx_count
  {
    cdr << ros_message->rx_count;
  }

  // Field name: tx_count
  {
    cdr << ros_message->tx_count;
  }

  // Field name: crc_errors_host
  {
    cdr << ros_message->crc_errors_host;
  }

  // Field name: crc_errors_plc
  {
    cdr << ros_message->crc_errors_plc;
  }

  // Field name: nack_count
  {
    cdr << ros_message->nack_count;
  }

  // Field name: retry_count
  {
    cdr << ros_message->retry_count;
  }

  // Field name: dropped_count
  {
    cdr << ros_message->dropped_count;
  }

  // Field name: estop
  {
    cdr << (ros_message->estop ? true : false);
  }

  // Field name: stop_button
  {
    cdr << (ros_message->stop_button ? true : false);
  }

  // Field name: start_button
  {
    cdr << (ros_message->start_button ? true : false);
  }

  // Field name: bumper_left
  {
    cdr << (ros_message->bumper_left ? true : false);
  }

  // Field name: bumper_right
  {
    cdr << (ros_message->bumper_right ? true : false);
  }

  // Field name: charge_contact
  {
    cdr << (ros_message->charge_contact ? true : false);
  }

  // Field name: relay_fault
  {
    cdr << (ros_message->relay_fault ? true : false);
  }

  // Field name: horn
  {
    cdr << (ros_message->horn ? true : false);
  }

  // Field name: sensor_mask
  {
    cdr << ros_message->sensor_mask;
  }

  // Field name: cargo_mask
  {
    cdr << ros_message->cargo_mask;
  }

  // Field name: running_mask
  {
    cdr << ros_message->running_mask;
  }

  // Field name: fault_mask
  {
    cdr << ros_message->fault_mask;
  }

  // Field name: conveyor_mode
  {
    size_t size = 4;
    auto array_ptr = ros_message->conveyor_mode;
    cdr.serialize_array(array_ptr, size);
  }

  // Field name: tower_light_mask
  {
    cdr << ros_message->tower_light_mask;
  }

  // Field name: raw_valid
  {
    cdr << (ros_message->raw_valid ? true : false);
  }

  // Field name: x_mask
  {
    cdr << ros_message->x_mask;
  }

  // Field name: y_mask
  {
    cdr << ros_message->y_mask;
  }

  return true;
}

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_agv_interfaces
size_t get_serialized_size_key_agv_interfaces__msg__PlcState(
  const void * untyped_ros_message,
  size_t current_alignment)
{
  const _PlcState__ros_msg_type * ros_message = static_cast<const _PlcState__ros_msg_type *>(untyped_ros_message);
  (void)ros_message;

  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  (void)padding;
  (void)wchar_size;

  // Field name: header
  current_alignment += get_serialized_size_key_std_msgs__msg__Header(
    &(ros_message->header), current_alignment);

  // Field name: online
  {
    size_t item_size = sizeof(ros_message->online);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: port
  current_alignment += padding +
    eprosima::fastcdr::Cdr::alignment(current_alignment, padding) +
    (ros_message->port.size + 1);

  // Field name: firmware
  current_alignment += padding +
    eprosima::fastcdr::Cdr::alignment(current_alignment, padding) +
    (ros_message->firmware.size + 1);

  // Field name: uptime_ms
  {
    size_t item_size = sizeof(ros_message->uptime_ms);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: age_s
  {
    size_t item_size = sizeof(ros_message->age_s);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: rtt_ms
  {
    size_t item_size = sizeof(ros_message->rtt_ms);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: rx_count
  {
    size_t item_size = sizeof(ros_message->rx_count);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: tx_count
  {
    size_t item_size = sizeof(ros_message->tx_count);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: crc_errors_host
  {
    size_t item_size = sizeof(ros_message->crc_errors_host);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: crc_errors_plc
  {
    size_t item_size = sizeof(ros_message->crc_errors_plc);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: nack_count
  {
    size_t item_size = sizeof(ros_message->nack_count);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: retry_count
  {
    size_t item_size = sizeof(ros_message->retry_count);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: dropped_count
  {
    size_t item_size = sizeof(ros_message->dropped_count);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: estop
  {
    size_t item_size = sizeof(ros_message->estop);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: stop_button
  {
    size_t item_size = sizeof(ros_message->stop_button);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: start_button
  {
    size_t item_size = sizeof(ros_message->start_button);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: bumper_left
  {
    size_t item_size = sizeof(ros_message->bumper_left);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: bumper_right
  {
    size_t item_size = sizeof(ros_message->bumper_right);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: charge_contact
  {
    size_t item_size = sizeof(ros_message->charge_contact);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: relay_fault
  {
    size_t item_size = sizeof(ros_message->relay_fault);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: horn
  {
    size_t item_size = sizeof(ros_message->horn);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: sensor_mask
  {
    size_t item_size = sizeof(ros_message->sensor_mask);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: cargo_mask
  {
    size_t item_size = sizeof(ros_message->cargo_mask);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: running_mask
  {
    size_t item_size = sizeof(ros_message->running_mask);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: fault_mask
  {
    size_t item_size = sizeof(ros_message->fault_mask);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: conveyor_mode
  {
    size_t array_size = 4;
    auto array_ptr = ros_message->conveyor_mode;
    (void)array_ptr;
    size_t item_size = sizeof(array_ptr[0]);
    current_alignment += array_size * item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: tower_light_mask
  {
    size_t item_size = sizeof(ros_message->tower_light_mask);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: raw_valid
  {
    size_t item_size = sizeof(ros_message->raw_valid);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: x_mask
  {
    size_t item_size = sizeof(ros_message->x_mask);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  // Field name: y_mask
  {
    size_t item_size = sizeof(ros_message->y_mask);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  return current_alignment - initial_alignment;
}

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_agv_interfaces
size_t max_serialized_size_key_agv_interfaces__msg__PlcState(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment)
{
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  size_t last_member_size = 0;
  (void)last_member_size;
  (void)padding;
  (void)wchar_size;

  full_bounded = true;
  is_plain = true;
  // Field name: header
  {
    size_t array_size = 1;
    last_member_size = 0;
    for (size_t index = 0; index < array_size; ++index) {
      bool inner_full_bounded;
      bool inner_is_plain;
      size_t inner_size;
      inner_size =
        max_serialized_size_key_std_msgs__msg__Header(
        inner_full_bounded, inner_is_plain, current_alignment);
      last_member_size += inner_size;
      current_alignment += inner_size;
      full_bounded &= inner_full_bounded;
      is_plain &= inner_is_plain;
    }
  }

  // Field name: online
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Field name: port
  {
    size_t array_size = 1;
    full_bounded = false;
    is_plain = false;
    for (size_t index = 0; index < array_size; ++index) {
      current_alignment += padding +
        eprosima::fastcdr::Cdr::alignment(current_alignment, padding) +
        1;
    }
  }

  // Field name: firmware
  {
    size_t array_size = 1;
    full_bounded = false;
    is_plain = false;
    for (size_t index = 0; index < array_size; ++index) {
      current_alignment += padding +
        eprosima::fastcdr::Cdr::alignment(current_alignment, padding) +
        1;
    }
  }

  // Field name: uptime_ms
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }

  // Field name: age_s
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }

  // Field name: rtt_ms
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }

  // Field name: rx_count
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }

  // Field name: tx_count
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }

  // Field name: crc_errors_host
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }

  // Field name: crc_errors_plc
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }

  // Field name: nack_count
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }

  // Field name: retry_count
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }

  // Field name: dropped_count
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }

  // Field name: estop
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Field name: stop_button
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Field name: start_button
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Field name: bumper_left
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Field name: bumper_right
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Field name: charge_contact
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Field name: relay_fault
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Field name: horn
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Field name: sensor_mask
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Field name: cargo_mask
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Field name: running_mask
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Field name: fault_mask
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Field name: conveyor_mode
  {
    size_t array_size = 4;
    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Field name: tower_light_mask
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Field name: raw_valid
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }

  // Field name: x_mask
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }

  // Field name: y_mask
  {
    size_t array_size = 1;
    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }

  size_t ret_val = current_alignment - initial_alignment;
  if (is_plain) {
    // All members are plain, and type is not empty.
    // We still need to check that the in-memory alignment
    // is the same as the CDR mandated alignment.
    using DataType = agv_interfaces__msg__PlcState;
    is_plain =
      (
      offsetof(DataType, y_mask) +
      last_member_size
      ) == ret_val;
  }
  return ret_val;
}


static bool _PlcState__cdr_serialize(
  const void * untyped_ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  if (!untyped_ros_message) {
    fprintf(stderr, "ros message handle is null\n");
    return false;
  }
  const agv_interfaces__msg__PlcState * ros_message = static_cast<const agv_interfaces__msg__PlcState *>(untyped_ros_message);
  (void)ros_message;
  return cdr_serialize_agv_interfaces__msg__PlcState(ros_message, cdr);
}

static bool _PlcState__cdr_deserialize(
  eprosima::fastcdr::Cdr & cdr,
  void * untyped_ros_message)
{
  if (!untyped_ros_message) {
    fprintf(stderr, "ros message handle is null\n");
    return false;
  }
  agv_interfaces__msg__PlcState * ros_message = static_cast<agv_interfaces__msg__PlcState *>(untyped_ros_message);
  (void)ros_message;
  return cdr_deserialize_agv_interfaces__msg__PlcState(cdr, ros_message);
}

static uint32_t _PlcState__get_serialized_size(const void * untyped_ros_message)
{
  return static_cast<uint32_t>(
    get_serialized_size_agv_interfaces__msg__PlcState(
      untyped_ros_message, 0));
}

static size_t _PlcState__max_serialized_size(char & bounds_info)
{
  bool full_bounded;
  bool is_plain;
  size_t ret_val;

  ret_val = max_serialized_size_agv_interfaces__msg__PlcState(
    full_bounded, is_plain, 0);

  bounds_info =
    is_plain ? ROSIDL_TYPESUPPORT_FASTRTPS_PLAIN_TYPE :
    full_bounded ? ROSIDL_TYPESUPPORT_FASTRTPS_BOUNDED_TYPE : ROSIDL_TYPESUPPORT_FASTRTPS_UNBOUNDED_TYPE;
  return ret_val;
}


static message_type_support_callbacks_t __callbacks_PlcState = {
  "agv_interfaces::msg",
  "PlcState",
  _PlcState__cdr_serialize,
  _PlcState__cdr_deserialize,
  _PlcState__get_serialized_size,
  _PlcState__max_serialized_size,
  nullptr
};

static rosidl_message_type_support_t _PlcState__type_support = {
  rosidl_typesupport_fastrtps_c__identifier,
  &__callbacks_PlcState,
  get_message_typesupport_handle_function,
  &agv_interfaces__msg__PlcState__get_type_hash,
  &agv_interfaces__msg__PlcState__get_type_description,
  &agv_interfaces__msg__PlcState__get_type_description_sources,
};

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, agv_interfaces, msg, PlcState)() {
  return &_PlcState__type_support;
}

#if defined(__cplusplus)
}
#endif
