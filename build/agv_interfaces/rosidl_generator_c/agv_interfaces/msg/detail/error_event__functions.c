// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from agv_interfaces:msg/ErrorEvent.idl
// generated code does not contain a copyright notice
#include "agv_interfaces/msg/detail/error_event__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `stamp`
#include "builtin_interfaces/msg/detail/time__functions.h"
// Member `code`
// Member `source`
// Member `detail`
// Member `trace_id`
// Member `config_hash`
#include "rosidl_runtime_c/string_functions.h"

bool
agv_interfaces__msg__ErrorEvent__init(agv_interfaces__msg__ErrorEvent * msg)
{
  if (!msg) {
    return false;
  }
  // stamp
  if (!builtin_interfaces__msg__Time__init(&msg->stamp)) {
    agv_interfaces__msg__ErrorEvent__fini(msg);
    return false;
  }
  // code
  if (!rosidl_runtime_c__String__init(&msg->code)) {
    agv_interfaces__msg__ErrorEvent__fini(msg);
    return false;
  }
  // error_class
  // state
  // blocks
  // source
  if (!rosidl_runtime_c__String__init(&msg->source)) {
    agv_interfaces__msg__ErrorEvent__fini(msg);
    return false;
  }
  // detail
  if (!rosidl_runtime_c__String__init(&msg->detail)) {
    agv_interfaces__msg__ErrorEvent__fini(msg);
    return false;
  }
  // trace_id
  if (!rosidl_runtime_c__String__init(&msg->trace_id)) {
    agv_interfaces__msg__ErrorEvent__fini(msg);
    return false;
  }
  // config_hash
  if (!rosidl_runtime_c__String__init(&msg->config_hash)) {
    agv_interfaces__msg__ErrorEvent__fini(msg);
    return false;
  }
  // occurrences
  return true;
}

void
agv_interfaces__msg__ErrorEvent__fini(agv_interfaces__msg__ErrorEvent * msg)
{
  if (!msg) {
    return;
  }
  // stamp
  builtin_interfaces__msg__Time__fini(&msg->stamp);
  // code
  rosidl_runtime_c__String__fini(&msg->code);
  // error_class
  // state
  // blocks
  // source
  rosidl_runtime_c__String__fini(&msg->source);
  // detail
  rosidl_runtime_c__String__fini(&msg->detail);
  // trace_id
  rosidl_runtime_c__String__fini(&msg->trace_id);
  // config_hash
  rosidl_runtime_c__String__fini(&msg->config_hash);
  // occurrences
}

bool
agv_interfaces__msg__ErrorEvent__are_equal(const agv_interfaces__msg__ErrorEvent * lhs, const agv_interfaces__msg__ErrorEvent * rhs)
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
  // code
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->code), &(rhs->code)))
  {
    return false;
  }
  // error_class
  if (lhs->error_class != rhs->error_class) {
    return false;
  }
  // state
  if (lhs->state != rhs->state) {
    return false;
  }
  // blocks
  if (lhs->blocks != rhs->blocks) {
    return false;
  }
  // source
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->source), &(rhs->source)))
  {
    return false;
  }
  // detail
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->detail), &(rhs->detail)))
  {
    return false;
  }
  // trace_id
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->trace_id), &(rhs->trace_id)))
  {
    return false;
  }
  // config_hash
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->config_hash), &(rhs->config_hash)))
  {
    return false;
  }
  // occurrences
  if (lhs->occurrences != rhs->occurrences) {
    return false;
  }
  return true;
}

bool
agv_interfaces__msg__ErrorEvent__copy(
  const agv_interfaces__msg__ErrorEvent * input,
  agv_interfaces__msg__ErrorEvent * output)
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
  // code
  if (!rosidl_runtime_c__String__copy(
      &(input->code), &(output->code)))
  {
    return false;
  }
  // error_class
  output->error_class = input->error_class;
  // state
  output->state = input->state;
  // blocks
  output->blocks = input->blocks;
  // source
  if (!rosidl_runtime_c__String__copy(
      &(input->source), &(output->source)))
  {
    return false;
  }
  // detail
  if (!rosidl_runtime_c__String__copy(
      &(input->detail), &(output->detail)))
  {
    return false;
  }
  // trace_id
  if (!rosidl_runtime_c__String__copy(
      &(input->trace_id), &(output->trace_id)))
  {
    return false;
  }
  // config_hash
  if (!rosidl_runtime_c__String__copy(
      &(input->config_hash), &(output->config_hash)))
  {
    return false;
  }
  // occurrences
  output->occurrences = input->occurrences;
  return true;
}

agv_interfaces__msg__ErrorEvent *
agv_interfaces__msg__ErrorEvent__create(void)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__ErrorEvent * msg = (agv_interfaces__msg__ErrorEvent *)allocator.allocate(sizeof(agv_interfaces__msg__ErrorEvent), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(agv_interfaces__msg__ErrorEvent));
  bool success = agv_interfaces__msg__ErrorEvent__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
agv_interfaces__msg__ErrorEvent__destroy(agv_interfaces__msg__ErrorEvent * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    agv_interfaces__msg__ErrorEvent__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
agv_interfaces__msg__ErrorEvent__Sequence__init(agv_interfaces__msg__ErrorEvent__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__ErrorEvent * data = NULL;

  if (size) {
    if (size > SIZE_MAX / sizeof(agv_interfaces__msg__ErrorEvent)) {
      return false;
    }
    data = (agv_interfaces__msg__ErrorEvent *)allocator.zero_allocate(size, sizeof(agv_interfaces__msg__ErrorEvent), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = agv_interfaces__msg__ErrorEvent__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        agv_interfaces__msg__ErrorEvent__fini(&data[i - 1]);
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
agv_interfaces__msg__ErrorEvent__Sequence__fini(agv_interfaces__msg__ErrorEvent__Sequence * array)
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
      agv_interfaces__msg__ErrorEvent__fini(&array->data[i]);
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

agv_interfaces__msg__ErrorEvent__Sequence *
agv_interfaces__msg__ErrorEvent__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__ErrorEvent__Sequence * array = (agv_interfaces__msg__ErrorEvent__Sequence *)allocator.allocate(sizeof(agv_interfaces__msg__ErrorEvent__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = agv_interfaces__msg__ErrorEvent__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
agv_interfaces__msg__ErrorEvent__Sequence__destroy(agv_interfaces__msg__ErrorEvent__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    agv_interfaces__msg__ErrorEvent__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
agv_interfaces__msg__ErrorEvent__Sequence__are_equal(const agv_interfaces__msg__ErrorEvent__Sequence * lhs, const agv_interfaces__msg__ErrorEvent__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!agv_interfaces__msg__ErrorEvent__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
agv_interfaces__msg__ErrorEvent__Sequence__copy(
  const agv_interfaces__msg__ErrorEvent__Sequence * input,
  agv_interfaces__msg__ErrorEvent__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    if (input->size > SIZE_MAX / sizeof(agv_interfaces__msg__ErrorEvent)) {
      return false;
    }
    const size_t allocation_size =
      input->size * sizeof(agv_interfaces__msg__ErrorEvent);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    agv_interfaces__msg__ErrorEvent * data =
      (agv_interfaces__msg__ErrorEvent *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!agv_interfaces__msg__ErrorEvent__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          agv_interfaces__msg__ErrorEvent__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!agv_interfaces__msg__ErrorEvent__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
