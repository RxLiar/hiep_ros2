// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from agv_interfaces:msg/WheelState.idl
// generated code does not contain a copyright notice
#include "agv_interfaces/msg/detail/wheel_state__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/detail/header__functions.h"

bool
agv_interfaces__msg__WheelState__init(agv_interfaces__msg__WheelState * msg)
{
  if (!msg) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__init(&msg->header)) {
    agv_interfaces__msg__WheelState__fini(msg);
    return false;
  }
  // left_position_rad
  // right_position_rad
  // left_velocity_rad_s
  // right_velocity_rad_s
  // left_current_a
  // right_current_a
  // left_temperature_c
  // right_temperature_c
  // left_fault_code
  // right_fault_code
  // enabled
  return true;
}

void
agv_interfaces__msg__WheelState__fini(agv_interfaces__msg__WheelState * msg)
{
  if (!msg) {
    return;
  }
  // header
  std_msgs__msg__Header__fini(&msg->header);
  // left_position_rad
  // right_position_rad
  // left_velocity_rad_s
  // right_velocity_rad_s
  // left_current_a
  // right_current_a
  // left_temperature_c
  // right_temperature_c
  // left_fault_code
  // right_fault_code
  // enabled
}

bool
agv_interfaces__msg__WheelState__are_equal(const agv_interfaces__msg__WheelState * lhs, const agv_interfaces__msg__WheelState * rhs)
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
  // left_position_rad
  if (lhs->left_position_rad != rhs->left_position_rad) {
    return false;
  }
  // right_position_rad
  if (lhs->right_position_rad != rhs->right_position_rad) {
    return false;
  }
  // left_velocity_rad_s
  if (lhs->left_velocity_rad_s != rhs->left_velocity_rad_s) {
    return false;
  }
  // right_velocity_rad_s
  if (lhs->right_velocity_rad_s != rhs->right_velocity_rad_s) {
    return false;
  }
  // left_current_a
  if (lhs->left_current_a != rhs->left_current_a) {
    return false;
  }
  // right_current_a
  if (lhs->right_current_a != rhs->right_current_a) {
    return false;
  }
  // left_temperature_c
  if (lhs->left_temperature_c != rhs->left_temperature_c) {
    return false;
  }
  // right_temperature_c
  if (lhs->right_temperature_c != rhs->right_temperature_c) {
    return false;
  }
  // left_fault_code
  if (lhs->left_fault_code != rhs->left_fault_code) {
    return false;
  }
  // right_fault_code
  if (lhs->right_fault_code != rhs->right_fault_code) {
    return false;
  }
  // enabled
  if (lhs->enabled != rhs->enabled) {
    return false;
  }
  return true;
}

bool
agv_interfaces__msg__WheelState__copy(
  const agv_interfaces__msg__WheelState * input,
  agv_interfaces__msg__WheelState * output)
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
  // left_position_rad
  output->left_position_rad = input->left_position_rad;
  // right_position_rad
  output->right_position_rad = input->right_position_rad;
  // left_velocity_rad_s
  output->left_velocity_rad_s = input->left_velocity_rad_s;
  // right_velocity_rad_s
  output->right_velocity_rad_s = input->right_velocity_rad_s;
  // left_current_a
  output->left_current_a = input->left_current_a;
  // right_current_a
  output->right_current_a = input->right_current_a;
  // left_temperature_c
  output->left_temperature_c = input->left_temperature_c;
  // right_temperature_c
  output->right_temperature_c = input->right_temperature_c;
  // left_fault_code
  output->left_fault_code = input->left_fault_code;
  // right_fault_code
  output->right_fault_code = input->right_fault_code;
  // enabled
  output->enabled = input->enabled;
  return true;
}

agv_interfaces__msg__WheelState *
agv_interfaces__msg__WheelState__create(void)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__WheelState * msg = (agv_interfaces__msg__WheelState *)allocator.allocate(sizeof(agv_interfaces__msg__WheelState), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(agv_interfaces__msg__WheelState));
  bool success = agv_interfaces__msg__WheelState__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
agv_interfaces__msg__WheelState__destroy(agv_interfaces__msg__WheelState * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    agv_interfaces__msg__WheelState__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
agv_interfaces__msg__WheelState__Sequence__init(agv_interfaces__msg__WheelState__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__WheelState * data = NULL;

  if (size) {
    if (size > SIZE_MAX / sizeof(agv_interfaces__msg__WheelState)) {
      return false;
    }
    data = (agv_interfaces__msg__WheelState *)allocator.zero_allocate(size, sizeof(agv_interfaces__msg__WheelState), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = agv_interfaces__msg__WheelState__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        agv_interfaces__msg__WheelState__fini(&data[i - 1]);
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
agv_interfaces__msg__WheelState__Sequence__fini(agv_interfaces__msg__WheelState__Sequence * array)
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
      agv_interfaces__msg__WheelState__fini(&array->data[i]);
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

agv_interfaces__msg__WheelState__Sequence *
agv_interfaces__msg__WheelState__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__WheelState__Sequence * array = (agv_interfaces__msg__WheelState__Sequence *)allocator.allocate(sizeof(agv_interfaces__msg__WheelState__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = agv_interfaces__msg__WheelState__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
agv_interfaces__msg__WheelState__Sequence__destroy(agv_interfaces__msg__WheelState__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    agv_interfaces__msg__WheelState__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
agv_interfaces__msg__WheelState__Sequence__are_equal(const agv_interfaces__msg__WheelState__Sequence * lhs, const agv_interfaces__msg__WheelState__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!agv_interfaces__msg__WheelState__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
agv_interfaces__msg__WheelState__Sequence__copy(
  const agv_interfaces__msg__WheelState__Sequence * input,
  agv_interfaces__msg__WheelState__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    if (input->size > SIZE_MAX / sizeof(agv_interfaces__msg__WheelState)) {
      return false;
    }
    const size_t allocation_size =
      input->size * sizeof(agv_interfaces__msg__WheelState);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    agv_interfaces__msg__WheelState * data =
      (agv_interfaces__msg__WheelState *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!agv_interfaces__msg__WheelState__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          agv_interfaces__msg__WheelState__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!agv_interfaces__msg__WheelState__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
