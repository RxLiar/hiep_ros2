// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from agv_interfaces:msg/PlcIoState.idl
// generated code does not contain a copyright notice
#include "agv_interfaces/msg/detail/plc_io_state__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/detail/header__functions.h"

bool
agv_interfaces__msg__PlcIoState__init(agv_interfaces__msg__PlcIoState * msg)
{
  if (!msg) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__init(&msg->header)) {
    agv_interfaces__msg__PlcIoState__fini(msg);
    return false;
  }
  // online
  // estop_hw
  // start_button
  // stop_button
  // bumper_left
  // bumper_right
  // cargo_present
  // tower_light_mask
  // sensor_mask
  // pio_in_mask
  // pio_out_mask
  return true;
}

void
agv_interfaces__msg__PlcIoState__fini(agv_interfaces__msg__PlcIoState * msg)
{
  if (!msg) {
    return;
  }
  // header
  std_msgs__msg__Header__fini(&msg->header);
  // online
  // estop_hw
  // start_button
  // stop_button
  // bumper_left
  // bumper_right
  // cargo_present
  // tower_light_mask
  // sensor_mask
  // pio_in_mask
  // pio_out_mask
}

bool
agv_interfaces__msg__PlcIoState__are_equal(const agv_interfaces__msg__PlcIoState * lhs, const agv_interfaces__msg__PlcIoState * rhs)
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
  // estop_hw
  if (lhs->estop_hw != rhs->estop_hw) {
    return false;
  }
  // start_button
  if (lhs->start_button != rhs->start_button) {
    return false;
  }
  // stop_button
  if (lhs->stop_button != rhs->stop_button) {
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
  // cargo_present
  if (lhs->cargo_present != rhs->cargo_present) {
    return false;
  }
  // tower_light_mask
  if (lhs->tower_light_mask != rhs->tower_light_mask) {
    return false;
  }
  // sensor_mask
  if (lhs->sensor_mask != rhs->sensor_mask) {
    return false;
  }
  // pio_in_mask
  if (lhs->pio_in_mask != rhs->pio_in_mask) {
    return false;
  }
  // pio_out_mask
  if (lhs->pio_out_mask != rhs->pio_out_mask) {
    return false;
  }
  return true;
}

bool
agv_interfaces__msg__PlcIoState__copy(
  const agv_interfaces__msg__PlcIoState * input,
  agv_interfaces__msg__PlcIoState * output)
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
  // estop_hw
  output->estop_hw = input->estop_hw;
  // start_button
  output->start_button = input->start_button;
  // stop_button
  output->stop_button = input->stop_button;
  // bumper_left
  output->bumper_left = input->bumper_left;
  // bumper_right
  output->bumper_right = input->bumper_right;
  // cargo_present
  output->cargo_present = input->cargo_present;
  // tower_light_mask
  output->tower_light_mask = input->tower_light_mask;
  // sensor_mask
  output->sensor_mask = input->sensor_mask;
  // pio_in_mask
  output->pio_in_mask = input->pio_in_mask;
  // pio_out_mask
  output->pio_out_mask = input->pio_out_mask;
  return true;
}

agv_interfaces__msg__PlcIoState *
agv_interfaces__msg__PlcIoState__create(void)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__PlcIoState * msg = (agv_interfaces__msg__PlcIoState *)allocator.allocate(sizeof(agv_interfaces__msg__PlcIoState), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(agv_interfaces__msg__PlcIoState));
  bool success = agv_interfaces__msg__PlcIoState__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
agv_interfaces__msg__PlcIoState__destroy(agv_interfaces__msg__PlcIoState * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    agv_interfaces__msg__PlcIoState__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
agv_interfaces__msg__PlcIoState__Sequence__init(agv_interfaces__msg__PlcIoState__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__PlcIoState * data = NULL;

  if (size) {
    if (size > SIZE_MAX / sizeof(agv_interfaces__msg__PlcIoState)) {
      return false;
    }
    data = (agv_interfaces__msg__PlcIoState *)allocator.zero_allocate(size, sizeof(agv_interfaces__msg__PlcIoState), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = agv_interfaces__msg__PlcIoState__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        agv_interfaces__msg__PlcIoState__fini(&data[i - 1]);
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
agv_interfaces__msg__PlcIoState__Sequence__fini(agv_interfaces__msg__PlcIoState__Sequence * array)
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
      agv_interfaces__msg__PlcIoState__fini(&array->data[i]);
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

agv_interfaces__msg__PlcIoState__Sequence *
agv_interfaces__msg__PlcIoState__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__PlcIoState__Sequence * array = (agv_interfaces__msg__PlcIoState__Sequence *)allocator.allocate(sizeof(agv_interfaces__msg__PlcIoState__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = agv_interfaces__msg__PlcIoState__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
agv_interfaces__msg__PlcIoState__Sequence__destroy(agv_interfaces__msg__PlcIoState__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    agv_interfaces__msg__PlcIoState__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
agv_interfaces__msg__PlcIoState__Sequence__are_equal(const agv_interfaces__msg__PlcIoState__Sequence * lhs, const agv_interfaces__msg__PlcIoState__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!agv_interfaces__msg__PlcIoState__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
agv_interfaces__msg__PlcIoState__Sequence__copy(
  const agv_interfaces__msg__PlcIoState__Sequence * input,
  agv_interfaces__msg__PlcIoState__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    if (input->size > SIZE_MAX / sizeof(agv_interfaces__msg__PlcIoState)) {
      return false;
    }
    const size_t allocation_size =
      input->size * sizeof(agv_interfaces__msg__PlcIoState);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    agv_interfaces__msg__PlcIoState * data =
      (agv_interfaces__msg__PlcIoState *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!agv_interfaces__msg__PlcIoState__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          agv_interfaces__msg__PlcIoState__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!agv_interfaces__msg__PlcIoState__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
