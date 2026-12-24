// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from agv_interfaces:msg/PlcCmdResult.idl
// generated code does not contain a copyright notice
#include "agv_interfaces/msg/detail/plc_cmd_result__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `stamp`
#include "builtin_interfaces/msg/detail/time__functions.h"
// Member `command`
// Member `description`
// Member `reason`
#include "rosidl_runtime_c/string_functions.h"

bool
agv_interfaces__msg__PlcCmdResult__init(agv_interfaces__msg__PlcCmdResult * msg)
{
  if (!msg) {
    return false;
  }
  // stamp
  if (!builtin_interfaces__msg__Time__init(&msg->stamp)) {
    agv_interfaces__msg__PlcCmdResult__fini(msg);
    return false;
  }
  // command
  if (!rosidl_runtime_c__String__init(&msg->command)) {
    agv_interfaces__msg__PlcCmdResult__fini(msg);
    return false;
  }
  // description
  if (!rosidl_runtime_c__String__init(&msg->description)) {
    agv_interfaces__msg__PlcCmdResult__fini(msg);
    return false;
  }
  // ok
  // reason
  if (!rosidl_runtime_c__String__init(&msg->reason)) {
    agv_interfaces__msg__PlcCmdResult__fini(msg);
    return false;
  }
  // latency_ms
  return true;
}

void
agv_interfaces__msg__PlcCmdResult__fini(agv_interfaces__msg__PlcCmdResult * msg)
{
  if (!msg) {
    return;
  }
  // stamp
  builtin_interfaces__msg__Time__fini(&msg->stamp);
  // command
  rosidl_runtime_c__String__fini(&msg->command);
  // description
  rosidl_runtime_c__String__fini(&msg->description);
  // ok
  // reason
  rosidl_runtime_c__String__fini(&msg->reason);
  // latency_ms
}

bool
agv_interfaces__msg__PlcCmdResult__are_equal(const agv_interfaces__msg__PlcCmdResult * lhs, const agv_interfaces__msg__PlcCmdResult * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // stamp
  if (!builtin_interfaces__msg__Time__are_equal(
      &(lhs->stamp), &(rhs->stamp)))
  {
    return false;
  }
  // command
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->command), &(rhs->command)))
  {
    return false;
  }
  // description
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->description), &(rhs->description)))
  {
    return false;
  }
  // ok
  if (lhs->ok != rhs->ok) {
    return false;
  }
  // reason
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->reason), &(rhs->reason)))
  {
    return false;
  }
  // latency_ms
  if (lhs->latency_ms != rhs->latency_ms) {
    return false;
  }
  return true;
}

bool
agv_interfaces__msg__PlcCmdResult__copy(
  const agv_interfaces__msg__PlcCmdResult * input,
  agv_interfaces__msg__PlcCmdResult * output)
{
  if (!input || !output) {
    return false;
  }
  // stamp
  if (!builtin_interfaces__msg__Time__copy(
      &(input->stamp), &(output->stamp)))
  {
    return false;
  }
  // command
  if (!rosidl_runtime_c__String__copy(
      &(input->command), &(output->command)))
  {
    return false;
  }
  // description
  if (!rosidl_runtime_c__String__copy(
      &(input->description), &(output->description)))
  {
    return false;
  }
  // ok
  output->ok = input->ok;
  // reason
  if (!rosidl_runtime_c__String__copy(
      &(input->reason), &(output->reason)))
  {
    return false;
  }
  // latency_ms
  output->latency_ms = input->latency_ms;
  return true;
}

agv_interfaces__msg__PlcCmdResult *
agv_interfaces__msg__PlcCmdResult__create(void)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__PlcCmdResult * msg = (agv_interfaces__msg__PlcCmdResult *)allocator.allocate(sizeof(agv_interfaces__msg__PlcCmdResult), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(agv_interfaces__msg__PlcCmdResult));
  bool success = agv_interfaces__msg__PlcCmdResult__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
agv_interfaces__msg__PlcCmdResult__destroy(agv_interfaces__msg__PlcCmdResult * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    agv_interfaces__msg__PlcCmdResult__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
agv_interfaces__msg__PlcCmdResult__Sequence__init(agv_interfaces__msg__PlcCmdResult__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__PlcCmdResult * data = NULL;

  if (size) {
    if (size > SIZE_MAX / sizeof(agv_interfaces__msg__PlcCmdResult)) {
      return false;
    }
    data = (agv_interfaces__msg__PlcCmdResult *)allocator.zero_allocate(size, sizeof(agv_interfaces__msg__PlcCmdResult), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = agv_interfaces__msg__PlcCmdResult__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        agv_interfaces__msg__PlcCmdResult__fini(&data[i - 1]);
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
agv_interfaces__msg__PlcCmdResult__Sequence__fini(agv_interfaces__msg__PlcCmdResult__Sequence * array)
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
      agv_interfaces__msg__PlcCmdResult__fini(&array->data[i]);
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

agv_interfaces__msg__PlcCmdResult__Sequence *
agv_interfaces__msg__PlcCmdResult__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__PlcCmdResult__Sequence * array = (agv_interfaces__msg__PlcCmdResult__Sequence *)allocator.allocate(sizeof(agv_interfaces__msg__PlcCmdResult__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = agv_interfaces__msg__PlcCmdResult__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
agv_interfaces__msg__PlcCmdResult__Sequence__destroy(agv_interfaces__msg__PlcCmdResult__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    agv_interfaces__msg__PlcCmdResult__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
agv_interfaces__msg__PlcCmdResult__Sequence__are_equal(const agv_interfaces__msg__PlcCmdResult__Sequence * lhs, const agv_interfaces__msg__PlcCmdResult__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!agv_interfaces__msg__PlcCmdResult__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
agv_interfaces__msg__PlcCmdResult__Sequence__copy(
  const agv_interfaces__msg__PlcCmdResult__Sequence * input,
  agv_interfaces__msg__PlcCmdResult__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    if (input->size > SIZE_MAX / sizeof(agv_interfaces__msg__PlcCmdResult)) {
      return false;
    }
    const size_t allocation_size =
      input->size * sizeof(agv_interfaces__msg__PlcCmdResult);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    agv_interfaces__msg__PlcCmdResult * data =
      (agv_interfaces__msg__PlcCmdResult *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!agv_interfaces__msg__PlcCmdResult__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          agv_interfaces__msg__PlcCmdResult__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!agv_interfaces__msg__PlcCmdResult__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
