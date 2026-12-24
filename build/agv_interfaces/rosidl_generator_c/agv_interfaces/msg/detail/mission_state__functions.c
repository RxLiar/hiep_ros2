// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from agv_interfaces:msg/MissionState.idl
// generated code does not contain a copyright notice
#include "agv_interfaces/msg/detail/mission_state__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/detail/header__functions.h"
// Member `order_id`
// Member `order_type`
// Member `source`
// Member `current_station`
// Member `error_code`
// Member `detail`
#include "rosidl_runtime_c/string_functions.h"

bool
agv_interfaces__msg__MissionState__init(agv_interfaces__msg__MissionState * msg)
{
  if (!msg) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__init(&msg->header)) {
    agv_interfaces__msg__MissionState__fini(msg);
    return false;
  }
  // order_id
  if (!rosidl_runtime_c__String__init(&msg->order_id)) {
    agv_interfaces__msg__MissionState__fini(msg);
    return false;
  }
  // order_type
  if (!rosidl_runtime_c__String__init(&msg->order_type)) {
    agv_interfaces__msg__MissionState__fini(msg);
    return false;
  }
  // source
  if (!rosidl_runtime_c__String__init(&msg->source)) {
    agv_interfaces__msg__MissionState__fini(msg);
    return false;
  }
  // state
  // current_step_index
  // total_steps
  // current_station
  if (!rosidl_runtime_c__String__init(&msg->current_station)) {
    agv_interfaces__msg__MissionState__fini(msg);
    return false;
  }
  // progress_pct
  // error_code
  if (!rosidl_runtime_c__String__init(&msg->error_code)) {
    agv_interfaces__msg__MissionState__fini(msg);
    return false;
  }
  // detail
  if (!rosidl_runtime_c__String__init(&msg->detail)) {
    agv_interfaces__msg__MissionState__fini(msg);
    return false;
  }
  return true;
}

void
agv_interfaces__msg__MissionState__fini(agv_interfaces__msg__MissionState * msg)
{
  if (!msg) {
    return;
  }
  // header
  std_msgs__msg__Header__fini(&msg->header);
  // order_id
  rosidl_runtime_c__String__fini(&msg->order_id);
  // order_type
  rosidl_runtime_c__String__fini(&msg->order_type);
  // source
  rosidl_runtime_c__String__fini(&msg->source);
  // state
  // current_step_index
  // total_steps
  // current_station
  rosidl_runtime_c__String__fini(&msg->current_station);
  // progress_pct
  // error_code
  rosidl_runtime_c__String__fini(&msg->error_code);
  // detail
  rosidl_runtime_c__String__fini(&msg->detail);
}

bool
agv_interfaces__msg__MissionState__are_equal(const agv_interfaces__msg__MissionState * lhs, const agv_interfaces__msg__MissionState * rhs)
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
  // order_id
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->order_id), &(rhs->order_id)))
  {
    return false;
  }
  // order_type
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->order_type), &(rhs->order_type)))
  {
    return false;
  }
  // source
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->source), &(rhs->source)))
  {
    return false;
  }
  // state
  if (lhs->state != rhs->state) {
    return false;
  }
  // current_step_index
  if (lhs->current_step_index != rhs->current_step_index) {
    return false;
  }
  // total_steps
  if (lhs->total_steps != rhs->total_steps) {
    return false;
  }
  // current_station
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->current_station), &(rhs->current_station)))
  {
    return false;
  }
  // progress_pct
  if (lhs->progress_pct != rhs->progress_pct) {
    return false;
  }
  // error_code
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->error_code), &(rhs->error_code)))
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
agv_interfaces__msg__MissionState__copy(
  const agv_interfaces__msg__MissionState * input,
  agv_interfaces__msg__MissionState * output)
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
  // order_id
  if (!rosidl_runtime_c__String__copy(
      &(input->order_id), &(output->order_id)))
  {
    return false;
  }
  // order_type
  if (!rosidl_runtime_c__String__copy(
      &(input->order_type), &(output->order_type)))
  {
    return false;
  }
  // source
  if (!rosidl_runtime_c__String__copy(
      &(input->source), &(output->source)))
  {
    return false;
  }
  // state
  output->state = input->state;
  // current_step_index
  output->current_step_index = input->current_step_index;
  // total_steps
  output->total_steps = input->total_steps;
  // current_station
  if (!rosidl_runtime_c__String__copy(
      &(input->current_station), &(output->current_station)))
  {
    return false;
  }
  // progress_pct
  output->progress_pct = input->progress_pct;
  // error_code
  if (!rosidl_runtime_c__String__copy(
      &(input->error_code), &(output->error_code)))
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

agv_interfaces__msg__MissionState *
agv_interfaces__msg__MissionState__create(void)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__MissionState * msg = (agv_interfaces__msg__MissionState *)allocator.allocate(sizeof(agv_interfaces__msg__MissionState), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(agv_interfaces__msg__MissionState));
  bool success = agv_interfaces__msg__MissionState__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
agv_interfaces__msg__MissionState__destroy(agv_interfaces__msg__MissionState * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    agv_interfaces__msg__MissionState__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
agv_interfaces__msg__MissionState__Sequence__init(agv_interfaces__msg__MissionState__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__MissionState * data = NULL;

  if (size) {
    if (size > SIZE_MAX / sizeof(agv_interfaces__msg__MissionState)) {
      return false;
    }
    data = (agv_interfaces__msg__MissionState *)allocator.zero_allocate(size, sizeof(agv_interfaces__msg__MissionState), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = agv_interfaces__msg__MissionState__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        agv_interfaces__msg__MissionState__fini(&data[i - 1]);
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
agv_interfaces__msg__MissionState__Sequence__fini(agv_interfaces__msg__MissionState__Sequence * array)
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
      agv_interfaces__msg__MissionState__fini(&array->data[i]);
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

agv_interfaces__msg__MissionState__Sequence *
agv_interfaces__msg__MissionState__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__MissionState__Sequence * array = (agv_interfaces__msg__MissionState__Sequence *)allocator.allocate(sizeof(agv_interfaces__msg__MissionState__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = agv_interfaces__msg__MissionState__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
agv_interfaces__msg__MissionState__Sequence__destroy(agv_interfaces__msg__MissionState__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    agv_interfaces__msg__MissionState__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
agv_interfaces__msg__MissionState__Sequence__are_equal(const agv_interfaces__msg__MissionState__Sequence * lhs, const agv_interfaces__msg__MissionState__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!agv_interfaces__msg__MissionState__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
agv_interfaces__msg__MissionState__Sequence__copy(
  const agv_interfaces__msg__MissionState__Sequence * input,
  agv_interfaces__msg__MissionState__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    if (input->size > SIZE_MAX / sizeof(agv_interfaces__msg__MissionState)) {
      return false;
    }
    const size_t allocation_size =
      input->size * sizeof(agv_interfaces__msg__MissionState);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    agv_interfaces__msg__MissionState * data =
      (agv_interfaces__msg__MissionState *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!agv_interfaces__msg__MissionState__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          agv_interfaces__msg__MissionState__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!agv_interfaces__msg__MissionState__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
