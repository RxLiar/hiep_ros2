// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from agv_interfaces:msg/CommLink.idl
// generated code does not contain a copyright notice
#include "agv_interfaces/msg/detail/comm_link__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `name`
// Member `protocol`
// Member `last_error_code`
// Member `detail`
#include "rosidl_runtime_c/string_functions.h"

bool
agv_interfaces__msg__CommLink__init(agv_interfaces__msg__CommLink * msg)
{
  if (!msg) {
    return false;
  }
  // name
  if (!rosidl_runtime_c__String__init(&msg->name)) {
    agv_interfaces__msg__CommLink__fini(msg);
    return false;
  }
  // protocol
  if (!rosidl_runtime_c__String__init(&msg->protocol)) {
    agv_interfaces__msg__CommLink__fini(msg);
    return false;
  }
  // state
  // last_rx_age_s
  // rx_count
  // tx_count
  // error_count
  // latency_ms
  // last_error_code
  if (!rosidl_runtime_c__String__init(&msg->last_error_code)) {
    agv_interfaces__msg__CommLink__fini(msg);
    return false;
  }
  // detail
  if (!rosidl_runtime_c__String__init(&msg->detail)) {
    agv_interfaces__msg__CommLink__fini(msg);
    return false;
  }
  return true;
}

void
agv_interfaces__msg__CommLink__fini(agv_interfaces__msg__CommLink * msg)
{
  if (!msg) {
    return;
  }
  // name
  rosidl_runtime_c__String__fini(&msg->name);
  // protocol
  rosidl_runtime_c__String__fini(&msg->protocol);
  // state
  // last_rx_age_s
  // rx_count
  // tx_count
  // error_count
  // latency_ms
  // last_error_code
  rosidl_runtime_c__String__fini(&msg->last_error_code);
  // detail
  rosidl_runtime_c__String__fini(&msg->detail);
}

bool
agv_interfaces__msg__CommLink__are_equal(const agv_interfaces__msg__CommLink * lhs, const agv_interfaces__msg__CommLink * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // name
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->name), &(rhs->name)))
  {
    return false;
  }
  // protocol
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->protocol), &(rhs->protocol)))
  {
    return false;
  }
  // state
  if (lhs->state != rhs->state) {
    return false;
  }
  // last_rx_age_s
  if (lhs->last_rx_age_s != rhs->last_rx_age_s) {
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
  // latency_ms
  if (lhs->latency_ms != rhs->latency_ms) {
    return false;
  }
  // last_error_code
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->last_error_code), &(rhs->last_error_code)))
  {
    return false;
  }
  // detail
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->detail), &(rhs->detail)))
  {
    return false;
  }
  return true;
}

bool
agv_interfaces__msg__CommLink__copy(
  const agv_interfaces__msg__CommLink * input,
  agv_interfaces__msg__CommLink * output)
{
  if (!input || !output) {
    return false;
  }
  // name
  if (!rosidl_runtime_c__String__copy(
      &(input->name), &(output->name)))
  {
    return false;
  }
  // protocol
  if (!rosidl_runtime_c__String__copy(
      &(input->protocol), &(output->protocol)))
  {
    return false;
  }
  // state
  output->state = input->state;
  // last_rx_age_s
  output->last_rx_age_s = input->last_rx_age_s;
  // rx_count
  output->rx_count = input->rx_count;
  // tx_count
  output->tx_count = input->tx_count;
  // error_count
  output->error_count = input->error_count;
  // latency_ms
  output->latency_ms = input->latency_ms;
  // last_error_code
  if (!rosidl_runtime_c__String__copy(
      &(input->last_error_code), &(output->last_error_code)))
  {
    return false;
  }
  // detail
  if (!rosidl_runtime_c__String__copy(
      &(input->detail), &(output->detail)))
  {
    return false;
  }
  return true;
}

agv_interfaces__msg__CommLink *
agv_interfaces__msg__CommLink__create(void)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__CommLink * msg = (agv_interfaces__msg__CommLink *)allocator.allocate(sizeof(agv_interfaces__msg__CommLink), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(agv_interfaces__msg__CommLink));
  bool success = agv_interfaces__msg__CommLink__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
agv_interfaces__msg__CommLink__destroy(agv_interfaces__msg__CommLink * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    agv_interfaces__msg__CommLink__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
agv_interfaces__msg__CommLink__Sequence__init(agv_interfaces__msg__CommLink__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__CommLink * data = NULL;

  if (size) {
    if (size > SIZE_MAX / sizeof(agv_interfaces__msg__CommLink)) {
      return false;
    }
    data = (agv_interfaces__msg__CommLink *)allocator.zero_allocate(size, sizeof(agv_interfaces__msg__CommLink), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = agv_interfaces__msg__CommLink__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        agv_interfaces__msg__CommLink__fini(&data[i - 1]);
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
agv_interfaces__msg__CommLink__Sequence__fini(agv_interfaces__msg__CommLink__Sequence * array)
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
      agv_interfaces__msg__CommLink__fini(&array->data[i]);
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

agv_interfaces__msg__CommLink__Sequence *
agv_interfaces__msg__CommLink__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__CommLink__Sequence * array = (agv_interfaces__msg__CommLink__Sequence *)allocator.allocate(sizeof(agv_interfaces__msg__CommLink__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = agv_interfaces__msg__CommLink__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
agv_interfaces__msg__CommLink__Sequence__destroy(agv_interfaces__msg__CommLink__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    agv_interfaces__msg__CommLink__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
agv_interfaces__msg__CommLink__Sequence__are_equal(const agv_interfaces__msg__CommLink__Sequence * lhs, const agv_interfaces__msg__CommLink__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!agv_interfaces__msg__CommLink__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
agv_interfaces__msg__CommLink__Sequence__copy(
  const agv_interfaces__msg__CommLink__Sequence * input,
  agv_interfaces__msg__CommLink__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    if (input->size > SIZE_MAX / sizeof(agv_interfaces__msg__CommLink)) {
      return false;
    }
    const size_t allocation_size =
      input->size * sizeof(agv_interfaces__msg__CommLink);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    agv_interfaces__msg__CommLink * data =
      (agv_interfaces__msg__CommLink *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!agv_interfaces__msg__CommLink__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          agv_interfaces__msg__CommLink__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!agv_interfaces__msg__CommLink__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
