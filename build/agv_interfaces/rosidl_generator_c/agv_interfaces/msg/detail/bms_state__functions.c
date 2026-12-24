// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from agv_interfaces:msg/BmsState.idl
// generated code does not contain a copyright notice
#include "agv_interfaces/msg/detail/bms_state__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/detail/header__functions.h"
// Member `transport`
// Member `detail`
// Member `part_number`
#include "rosidl_runtime_c/string_functions.h"

bool
agv_interfaces__msg__BmsState__init(agv_interfaces__msg__BmsState * msg)
{
  if (!msg) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__init(&msg->header)) {
    agv_interfaces__msg__BmsState__fini(msg);
    return false;
  }
  // online
  // transport
  if (!rosidl_runtime_c__String__init(&msg->transport)) {
    agv_interfaces__msg__BmsState__fini(msg);
    return false;
  }
  // detail
  if (!rosidl_runtime_c__String__init(&msg->detail)) {
    agv_interfaces__msg__BmsState__fini(msg);
    return false;
  }
  // age_s
  // rx_count
  // tx_count
  // error_count
  // voltage_v
  // current_a
  // temperature_c
  // soc_pct
  // soh_pct
  // remaining_ah
  // remaining_wh
  // time_to_full_min
  // time_to_empty_min
  // cycles
  // charging
  // status_bits
  // part_number
  if (!rosidl_runtime_c__String__init(&msg->part_number)) {
    agv_interfaces__msg__BmsState__fini(msg);
    return false;
  }
  // cells
  // fw_version
  return true;
}

void
agv_interfaces__msg__BmsState__fini(agv_interfaces__msg__BmsState * msg)
{
  if (!msg) {
    return;
  }
  // header
  std_msgs__msg__Header__fini(&msg->header);
  // online
  // transport
  rosidl_runtime_c__String__fini(&msg->transport);
  // detail
  rosidl_runtime_c__String__fini(&msg->detail);
  // age_s
  // rx_count
  // tx_count
  // error_count
  // voltage_v
  // current_a
  // temperature_c
  // soc_pct
  // soh_pct
  // remaining_ah
  // remaining_wh
  // time_to_full_min
  // time_to_empty_min
  // cycles
  // charging
  // status_bits
  // part_number
  rosidl_runtime_c__String__fini(&msg->part_number);
  // cells
  // fw_version
}

bool
agv_interfaces__msg__BmsState__are_equal(const agv_interfaces__msg__BmsState * lhs, const agv_interfaces__msg__BmsState * rhs)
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
  // transport
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->transport), &(rhs->transport)))
  {
    return false;
  }
  // detail
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->detail), &(rhs->detail)))
  {
    return false;
  }
  // age_s
  if (lhs->age_s != rhs->age_s) {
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
  // error_count
  if (lhs->error_count != rhs->error_count) {
    return false;
  }
  // voltage_v
  if (lhs->voltage_v != rhs->voltage_v) {
    return false;
  }
  // current_a
  if (lhs->current_a != rhs->current_a) {
    return false;
  }
  // temperature_c
  if (lhs->temperature_c != rhs->temperature_c) {
    return false;
  }
  // soc_pct
  if (lhs->soc_pct != rhs->soc_pct) {
    return false;
  }
  // soh_pct
  if (lhs->soh_pct != rhs->soh_pct) {
    return false;
  }
  // remaining_ah
  if (lhs->remaining_ah != rhs->remaining_ah) {
    return false;
  }
  // remaining_wh
  if (lhs->remaining_wh != rhs->remaining_wh) {
    return false;
  }
  // time_to_full_min
  if (lhs->time_to_full_min != rhs->time_to_full_min) {
    return false;
  }
  // time_to_empty_min
  if (lhs->time_to_empty_min != rhs->time_to_empty_min) {
    return false;
  }
  // cycles
  if (lhs->cycles != rhs->cycles) {
    return false;
  }
  // charging
  if (lhs->charging != rhs->charging) {
    return false;
  }
  // status_bits
  if (lhs->status_bits != rhs->status_bits) {
    return false;
  }
  // part_number
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->part_number), &(rhs->part_number)))
  {
    return false;
  }
  // cells
  if (lhs->cells != rhs->cells) {
    return false;
  }
  // fw_version
  if (lhs->fw_version != rhs->fw_version) {
    return false;
  }
  return true;
}

bool
agv_interfaces__msg__BmsState__copy(
  const agv_interfaces__msg__BmsState * input,
  agv_interfaces__msg__BmsState * output)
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
  // transport
  if (!rosidl_runtime_c__String__copy(
      &(input->transport), &(output->transport)))
  {
    return false;
  }
  // detail
  if (!rosidl_runtime_c__String__copy(
      &(input->detail), &(output->detail)))
  {
    return false;
  }
  // age_s
  output->age_s = input->age_s;
  // rx_count
  output->rx_count = input->rx_count;
  // tx_count
  output->tx_count = input->tx_count;
  // error_count
  output->error_count = input->error_count;
  // voltage_v
  output->voltage_v = input->voltage_v;
  // current_a
  output->current_a = input->current_a;
  // temperature_c
  output->temperature_c = input->temperature_c;
  // soc_pct
  output->soc_pct = input->soc_pct;
  // soh_pct
  output->soh_pct = input->soh_pct;
  // remaining_ah
  output->remaining_ah = input->remaining_ah;
  // remaining_wh
  output->remaining_wh = input->remaining_wh;
  // time_to_full_min
  output->time_to_full_min = input->time_to_full_min;
  // time_to_empty_min
  output->time_to_empty_min = input->time_to_empty_min;
  // cycles
  output->cycles = input->cycles;
  // charging
  output->charging = input->charging;
  // status_bits
  output->status_bits = input->status_bits;
  // part_number
  if (!rosidl_runtime_c__String__copy(
      &(input->part_number), &(output->part_number)))
  {
    return false;
  }
  // cells
  output->cells = input->cells;
  // fw_version
  output->fw_version = input->fw_version;
  return true;
}

agv_interfaces__msg__BmsState *
agv_interfaces__msg__BmsState__create(void)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__BmsState * msg = (agv_interfaces__msg__BmsState *)allocator.allocate(sizeof(agv_interfaces__msg__BmsState), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(agv_interfaces__msg__BmsState));
  bool success = agv_interfaces__msg__BmsState__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
agv_interfaces__msg__BmsState__destroy(agv_interfaces__msg__BmsState * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    agv_interfaces__msg__BmsState__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
agv_interfaces__msg__BmsState__Sequence__init(agv_interfaces__msg__BmsState__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__BmsState * data = NULL;

  if (size) {
    if (size > SIZE_MAX / sizeof(agv_interfaces__msg__BmsState)) {
      return false;
    }
    data = (agv_interfaces__msg__BmsState *)allocator.zero_allocate(size, sizeof(agv_interfaces__msg__BmsState), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = agv_interfaces__msg__BmsState__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        agv_interfaces__msg__BmsState__fini(&data[i - 1]);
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
agv_interfaces__msg__BmsState__Sequence__fini(agv_interfaces__msg__BmsState__Sequence * array)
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
      agv_interfaces__msg__BmsState__fini(&array->data[i]);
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

agv_interfaces__msg__BmsState__Sequence *
agv_interfaces__msg__BmsState__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__BmsState__Sequence * array = (agv_interfaces__msg__BmsState__Sequence *)allocator.allocate(sizeof(agv_interfaces__msg__BmsState__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = agv_interfaces__msg__BmsState__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
agv_interfaces__msg__BmsState__Sequence__destroy(agv_interfaces__msg__BmsState__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    agv_interfaces__msg__BmsState__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
agv_interfaces__msg__BmsState__Sequence__are_equal(const agv_interfaces__msg__BmsState__Sequence * lhs, const agv_interfaces__msg__BmsState__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!agv_interfaces__msg__BmsState__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
agv_interfaces__msg__BmsState__Sequence__copy(
  const agv_interfaces__msg__BmsState__Sequence * input,
  agv_interfaces__msg__BmsState__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    if (input->size > SIZE_MAX / sizeof(agv_interfaces__msg__BmsState)) {
      return false;
    }
    const size_t allocation_size =
      input->size * sizeof(agv_interfaces__msg__BmsState);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    agv_interfaces__msg__BmsState * data =
      (agv_interfaces__msg__BmsState *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!agv_interfaces__msg__BmsState__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          agv_interfaces__msg__BmsState__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!agv_interfaces__msg__BmsState__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
