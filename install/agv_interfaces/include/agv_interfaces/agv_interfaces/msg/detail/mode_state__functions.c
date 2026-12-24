// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from agv_interfaces:msg/ModeState.idl
// generated code does not contain a copyright notice
#include "agv_interfaces/msg/detail/mode_state__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/detail/header__functions.h"
// Member `reason`
// Member `blocking_errors`
// Member `authority_owner`
#include "rosidl_runtime_c/string_functions.h"

bool
agv_interfaces__msg__ModeState__init(agv_interfaces__msg__ModeState * msg)
{
  if (!msg) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__init(&msg->header)) {
    agv_interfaces__msg__ModeState__fini(msg);
    return false;
  }
  // mode
  // requested_mode
  // transition_allowed
  // reason
  if (!rosidl_runtime_c__String__init(&msg->reason)) {
    agv_interfaces__msg__ModeState__fini(msg);
    return false;
  }
  // blocking_errors
  if (!rosidl_runtime_c__String__Sequence__init(&msg->blocking_errors, 0)) {
    agv_interfaces__msg__ModeState__fini(msg);
    return false;
  }
  // dispatch_authority
  // authority_owner
  if (!rosidl_runtime_c__String__init(&msg->authority_owner)) {
    agv_interfaces__msg__ModeState__fini(msg);
    return false;
  }
  return true;
}

void
agv_interfaces__msg__ModeState__fini(agv_interfaces__msg__ModeState * msg)
{
  if (!msg) {
    return;
  }
  // header
  std_msgs__msg__Header__fini(&msg->header);
  // mode
  // requested_mode
  // transition_allowed
  // reason
  rosidl_runtime_c__String__fini(&msg->reason);
  // blocking_errors
  rosidl_runtime_c__String__Sequence__fini(&msg->blocking_errors);
  // dispatch_authority
  // authority_owner
  rosidl_runtime_c__String__fini(&msg->authority_owner);
}

bool
agv_interfaces__msg__ModeState__are_equal(const agv_interfaces__msg__ModeState * lhs, const agv_interfaces__msg__ModeState * rhs)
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
  // mode
  if (lhs->mode != rhs->mode) {
    return false;
  }
  // requested_mode
  if (lhs->requested_mode != rhs->requested_mode) {
    return false;
  }
  // transition_allowed
  if (lhs->transition_allowed != rhs->transition_allowed) {
    return false;
  }
  // reason
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->reason), &(rhs->reason)))
  {
    return false;
  }
  // blocking_errors
  if (!rosidl_runtime_c__String__Sequence__are_equal(
      &(lhs->blocking_errors), &(rhs->blocking_errors)))
  {
    return false;
  }
  // dispatch_authority
  if (lhs->dispatch_authority != rhs->dispatch_authority) {
    return false;
  }
  // authority_owner
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->authority_owner), &(rhs->authority_owner)))
  {
    return false;
  }
  return true;
}

bool
agv_interfaces__msg__ModeState__copy(
  const agv_interfaces__msg__ModeState * input,
  agv_interfaces__msg__ModeState * output)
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
  // mode
  output->mode = input->mode;
  // requested_mode
  output->requested_mode = input->requested_mode;
  // transition_allowed
  output->transition_allowed = input->transition_allowed;
  // reason
  if (!rosidl_runtime_c__String__copy(
      &(input->reason), &(output->reason)))
  {
    return false;
  }
  // blocking_errors
  if (!rosidl_runtime_c__String__Sequence__copy(
      &(input->blocking_errors), &(output->blocking_errors)))
  {
    return false;
  }
  // dispatch_authority
  output->dispatch_authority = input->dispatch_authority;
  // authority_owner
  if (!rosidl_runtime_c__String__copy(
      &(input->authority_owner), &(output->authority_owner)))
  {
    return false;
  }
  return true;
}

agv_interfaces__msg__ModeState *
agv_interfaces__msg__ModeState__create(void)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__ModeState * msg = (agv_interfaces__msg__ModeState *)allocator.allocate(sizeof(agv_interfaces__msg__ModeState), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(agv_interfaces__msg__ModeState));
  bool success = agv_interfaces__msg__ModeState__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
agv_interfaces__msg__ModeState__destroy(agv_interfaces__msg__ModeState * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    agv_interfaces__msg__ModeState__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
agv_interfaces__msg__ModeState__Sequence__init(agv_interfaces__msg__ModeState__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__ModeState * data = NULL;

  if (size) {
    if (size > SIZE_MAX / sizeof(agv_interfaces__msg__ModeState)) {
      return false;
    }
    data = (agv_interfaces__msg__ModeState *)allocator.zero_allocate(size, sizeof(agv_interfaces__msg__ModeState), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = agv_interfaces__msg__ModeState__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        agv_interfaces__msg__ModeState__fini(&data[i - 1]);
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
agv_interfaces__msg__ModeState__Sequence__fini(agv_interfaces__msg__ModeState__Sequence * array)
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
      agv_interfaces__msg__ModeState__fini(&array->data[i]);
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

agv_interfaces__msg__ModeState__Sequence *
agv_interfaces__msg__ModeState__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__ModeState__Sequence * array = (agv_interfaces__msg__ModeState__Sequence *)allocator.allocate(sizeof(agv_interfaces__msg__ModeState__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = agv_interfaces__msg__ModeState__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
agv_interfaces__msg__ModeState__Sequence__destroy(agv_interfaces__msg__ModeState__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    agv_interfaces__msg__ModeState__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
agv_interfaces__msg__ModeState__Sequence__are_equal(const agv_interfaces__msg__ModeState__Sequence * lhs, const agv_interfaces__msg__ModeState__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!agv_interfaces__msg__ModeState__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
agv_interfaces__msg__ModeState__Sequence__copy(
  const agv_interfaces__msg__ModeState__Sequence * input,
  agv_interfaces__msg__ModeState__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    if (input->size > SIZE_MAX / sizeof(agv_interfaces__msg__ModeState)) {
      return false;
    }
    const size_t allocation_size =
      input->size * sizeof(agv_interfaces__msg__ModeState);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    agv_interfaces__msg__ModeState * data =
      (agv_interfaces__msg__ModeState *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!agv_interfaces__msg__ModeState__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          agv_interfaces__msg__ModeState__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!agv_interfaces__msg__ModeState__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
