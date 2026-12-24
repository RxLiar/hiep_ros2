// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from agv_interfaces:msg/PlcState.idl
// generated code does not contain a copyright notice
#include "agv_interfaces/msg/detail/plc_state__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/detail/header__functions.h"
// Member `port`
// Member `firmware`
#include "rosidl_runtime_c/string_functions.h"

bool
agv_interfaces__msg__PlcState__init(agv_interfaces__msg__PlcState * msg)
{
  if (!msg) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__init(&msg->header)) {
    agv_interfaces__msg__PlcState__fini(msg);
    return false;
  }
  // online
  // port
  if (!rosidl_runtime_c__String__init(&msg->port)) {
    agv_interfaces__msg__PlcState__fini(msg);
    return false;
  }
  // firmware
  if (!rosidl_runtime_c__String__init(&msg->firmware)) {
    agv_interfaces__msg__PlcState__fini(msg);
    return false;
  }
  // uptime_ms
  // age_s
  // rtt_ms
  // rx_count
  // tx_count
  // crc_errors_host
  // crc_errors_plc
  // nack_count
  // retry_count
  // dropped_count
  // estop
  // stop_button
  // start_button
  // bumper_left
  // bumper_right
  // charge_contact
  // relay_fault
  // horn
  // sensor_mask
  // cargo_mask
  // running_mask
  // fault_mask
  // conveyor_mode
  // tower_light_mask
  // raw_valid
  // x_mask
  // y_mask
  return true;
}

void
agv_interfaces__msg__PlcState__fini(agv_interfaces__msg__PlcState * msg)
{
  if (!msg) {
    return;
  }
  // header
  std_msgs__msg__Header__fini(&msg->header);
  // online
  // port
  rosidl_runtime_c__String__fini(&msg->port);
  // firmware
  rosidl_runtime_c__String__fini(&msg->firmware);
  // uptime_ms
  // age_s
  // rtt_ms
  // rx_count
  // tx_count
  // crc_errors_host
  // crc_errors_plc
  // nack_count
  // retry_count
  // dropped_count
  // estop
  // stop_button
  // start_button
  // bumper_left
  // bumper_right
  // charge_contact
  // relay_fault
  // horn
  // sensor_mask
  // cargo_mask
  // running_mask
  // fault_mask
  // conveyor_mode
  // tower_light_mask
  // raw_valid
  // x_mask
  // y_mask
}

bool
agv_interfaces__msg__PlcState__are_equal(const agv_interfaces__msg__PlcState * lhs, const agv_interfaces__msg__PlcState * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__are_equal(
      &(lhs->header), &(rhs->header)))
  {
    return false;
  }
  // online
  if (lhs->online != rhs->online) {
    return false;
  }
  // port
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->port), &(rhs->port)))
  {
    return false;
  }
  // firmware
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->firmware), &(rhs->firmware)))
  {
    return false;
  }
  // uptime_ms
  if (lhs->uptime_ms != rhs->uptime_ms) {
    return false;
  }
  // age_s
  if (lhs->age_s != rhs->age_s) {
    return false;
  }
  // rtt_ms
  if (lhs->rtt_ms != rhs->rtt_ms) {
    return false;
  }
  // rx_count
  if (lhs->rx_count != rhs->rx_count) {
    return false;
  }
  // tx_count
  if (lhs->tx_count != rhs->tx_count) {
    return false;
  }
  // crc_errors_host
  if (lhs->crc_errors_host != rhs->crc_errors_host) {
    return false;
  }
  // crc_errors_plc
  if (lhs->crc_errors_plc != rhs->crc_errors_plc) {
    return false;
  }
  // nack_count
  if (lhs->nack_count != rhs->nack_count) {
    return false;
  }
  // retry_count
  if (lhs->retry_count != rhs->retry_count) {
    return false;
  }
  // dropped_count
  if (lhs->dropped_count != rhs->dropped_count) {
    return false;
  }
  // estop
  if (lhs->estop != rhs->estop) {
    return false;
  }
  // stop_button
  if (lhs->stop_button != rhs->stop_button) {
    return false;
  }
  // start_button
  if (lhs->start_button != rhs->start_button) {
    return false;
  }
  // bumper_left
  if (lhs->bumper_left != rhs->bumper_left) {
    return false;
  }
  // bumper_right
  if (lhs->bumper_right != rhs->bumper_right) {
    return false;
  }
  // charge_contact
  if (lhs->charge_contact != rhs->charge_contact) {
    return false;
  }
  // relay_fault
  if (lhs->relay_fault != rhs->relay_fault) {
    return false;
  }
  // horn
  if (lhs->horn != rhs->horn) {
    return false;
  }
  // sensor_mask
  if (lhs->sensor_mask != rhs->sensor_mask) {
    return false;
  }
  // cargo_mask
  if (lhs->cargo_mask != rhs->cargo_mask) {
    return false;
  }
  // running_mask
  if (lhs->running_mask != rhs->running_mask) {
    return false;
  }
  // fault_mask
  if (lhs->fault_mask != rhs->fault_mask) {
    return false;
  }
  // conveyor_mode
  for (size_t i = 0; i < 4; ++i) {
    if (lhs->conveyor_mode[i] != rhs->conveyor_mode[i]) {
      return false;
    }
  }
  // tower_light_mask
  if (lhs->tower_light_mask != rhs->tower_light_mask) {
    return false;
  }
  // raw_valid
  if (lhs->raw_valid != rhs->raw_valid) {
    return false;
  }
  // x_mask
  if (lhs->x_mask != rhs->x_mask) {
    return false;
  }
  // y_mask
  if (lhs->y_mask != rhs->y_mask) {
    return false;
  }
  return true;
}

bool
agv_interfaces__msg__PlcState__copy(
  const agv_interfaces__msg__PlcState * input,
  agv_interfaces__msg__PlcState * output)
{
  if (!input || !output) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__copy(
      &(input->header), &(output->header)))
  {
    return false;
  }
  // online
  output->online = input->online;
  // port
  if (!rosidl_runtime_c__String__copy(
      &(input->port), &(output->port)))
  {
    return false;
  }
  // firmware
  if (!rosidl_runtime_c__String__copy(
      &(input->firmware), &(output->firmware)))
  {
    return false;
  }
  // uptime_ms
  output->uptime_ms = input->uptime_ms;
  // age_s
  output->age_s = input->age_s;
  // rtt_ms
  output->rtt_ms = input->rtt_ms;
  // rx_count
  output->rx_count = input->rx_count;
  // tx_count
  output->tx_count = input->tx_count;
  // crc_errors_host
  output->crc_errors_host = input->crc_errors_host;
  // crc_errors_plc
  output->crc_errors_plc = input->crc_errors_plc;
  // nack_count
  output->nack_count = input->nack_count;
  // retry_count
  output->retry_count = input->retry_count;
  // dropped_count
  output->dropped_count = input->dropped_count;
  // estop
  output->estop = input->estop;
  // stop_button
  output->stop_button = input->stop_button;
  // start_button
  output->start_button = input->start_button;
  // bumper_left
  output->bumper_left = input->bumper_left;
  // bumper_right
  output->bumper_right = input->bumper_right;
  // charge_contact
  output->charge_contact = input->charge_contact;
  // relay_fault
  output->relay_fault = input->relay_fault;
  // horn
  output->horn = input->horn;
  // sensor_mask
  output->sensor_mask = input->sensor_mask;
  // cargo_mask
  output->cargo_mask = input->cargo_mask;
  // running_mask
  output->running_mask = input->running_mask;
  // fault_mask
  output->fault_mask = input->fault_mask;
  // conveyor_mode
  for (size_t i = 0; i < 4; ++i) {
    output->conveyor_mode[i] = input->conveyor_mode[i];
  }
  // tower_light_mask
  output->tower_light_mask = input->tower_light_mask;
  // raw_valid
  output->raw_valid = input->raw_valid;
  // x_mask
  output->x_mask = input->x_mask;
  // y_mask
  output->y_mask = input->y_mask;
  return true;
}

agv_interfaces__msg__PlcState *
agv_interfaces__msg__PlcState__create(void)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__PlcState * msg = (agv_interfaces__msg__PlcState *)allocator.allocate(sizeof(agv_interfaces__msg__PlcState), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(agv_interfaces__msg__PlcState));
  bool success = agv_interfaces__msg__PlcState__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
agv_interfaces__msg__PlcState__destroy(agv_interfaces__msg__PlcState * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    agv_interfaces__msg__PlcState__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
agv_interfaces__msg__PlcState__Sequence__init(agv_interfaces__msg__PlcState__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__PlcState * data = NULL;

  if (size) {
    if (size > SIZE_MAX / sizeof(agv_interfaces__msg__PlcState)) {
      return false;
    }
    data = (agv_interfaces__msg__PlcState *)allocator.zero_allocate(size, sizeof(agv_interfaces__msg__PlcState), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = agv_interfaces__msg__PlcState__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        agv_interfaces__msg__PlcState__fini(&data[i - 1]);
      }
      allocator.deallocate(data, allocator.state);
      return false;
    }
  }
  array->data = data;
  array->size = size;
  array->capacity = size;
  return true;
}

void
agv_interfaces__msg__PlcState__Sequence__fini(agv_interfaces__msg__PlcState__Sequence * array)
{
  if (!array) {
    return;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();

  if (array->data) {
    // ensure that data and capacity values are consistent
    assert(array->capacity > 0);
    // finalize all array elements
    for (size_t i = 0; i < array->capacity; ++i) {
      agv_interfaces__msg__PlcState__fini(&array->data[i]);
    }
    allocator.deallocate(array->data, allocator.state);
    array->data = NULL;
    array->size = 0;
    array->capacity = 0;
  } else {
    // ensure that data, size, and capacity values are consistent
    assert(0 == array->size);
    assert(0 == array->capacity);
  }
}

agv_interfaces__msg__PlcState__Sequence *
agv_interfaces__msg__PlcState__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__PlcState__Sequence * array = (agv_interfaces__msg__PlcState__Sequence *)allocator.allocate(sizeof(agv_interfaces__msg__PlcState__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = agv_interfaces__msg__PlcState__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
agv_interfaces__msg__PlcState__Sequence__destroy(agv_interfaces__msg__PlcState__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    agv_interfaces__msg__PlcState__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
agv_interfaces__msg__PlcState__Sequence__are_equal(const agv_interfaces__msg__PlcState__Sequence * lhs, const agv_interfaces__msg__PlcState__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!agv_interfaces__msg__PlcState__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
agv_interfaces__msg__PlcState__Sequence__copy(
  const agv_interfaces__msg__PlcState__Sequence * input,
  agv_interfaces__msg__PlcState__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    if (input->size > SIZE_MAX / sizeof(agv_interfaces__msg__PlcState)) {
      return false;
    }
    const size_t allocation_size =
      input->size * sizeof(agv_interfaces__msg__PlcState);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    agv_interfaces__msg__PlcState * data =
      (agv_interfaces__msg__PlcState *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!agv_interfaces__msg__PlcState__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          agv_interfaces__msg__PlcState__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!agv_interfaces__msg__PlcState__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
