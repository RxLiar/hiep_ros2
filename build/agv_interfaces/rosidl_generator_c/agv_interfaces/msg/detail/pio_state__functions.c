// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from agv_interfaces:msg/PioState.idl
// generated code does not contain a copyright notice
#include "agv_interfaces/msg/detail/pio_state__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/detail/header__functions.h"
// Member `station_id`
// Member `detail`
#include "rosidl_runtime_c/string_functions.h"

bool
agv_interfaces__msg__PioState__init(agv_interfaces__msg__PioState * msg)
{
  if (!msg) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__init(&msg->header)) {
    agv_interfaces__msg__PioState__fini(msg);
    return false;
  }
  // station_id
  if (!rosidl_runtime_c__String__init(&msg->station_id)) {
    agv_interfaces__msg__PioState__fini(msg);
    return false;
  }
  // valid
  // es_ok
  // ho_avbl
  // l_req
  // u_req
  // ready
  // tr_req
  // busy
  // compt
  // detail
  if (!rosidl_runtime_c__String__init(&msg->detail)) {
    agv_interfaces__msg__PioState__fini(msg);
    return false;
  }
  return true;
}

void
agv_interfaces__msg__PioState__fini(agv_interfaces__msg__PioState * msg)
{
  if (!msg) {
    return;
  }
  // header
  std_msgs__msg__Header__fini(&msg->header);
  // station_id
  rosidl_runtime_c__String__fini(&msg->station_id);
  // valid
  // es_ok
  // ho_avbl
  // l_req
  // u_req
  // ready
  // tr_req
  // busy
  // compt
  // detail
  rosidl_runtime_c__String__fini(&msg->detail);
}

bool
agv_interfaces__msg__PioState__are_equal(const agv_interfaces__msg__PioState * lhs, const agv_interfaces__msg__PioState * rhs)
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
  // station_id
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->station_id), &(rhs->station_id)))
  {
    return false;
  }
  // valid
  if (lhs->valid != rhs->valid) {
    return false;
  }
  // es_ok
  if (lhs->es_ok != rhs->es_ok) {
    return false;
  }
  // ho_avbl
  if (lhs->ho_avbl != rhs->ho_avbl) {
    return false;
  }
  // l_req
  if (lhs->l_req != rhs->l_req) {
    return false;
  }
  // u_req
  if (lhs->u_req != rhs->u_req) {
    return false;
  }
  // ready
  if (lhs->ready != rhs->ready) {
    return false;
  }
  // tr_req
  if (lhs->tr_req != rhs->tr_req) {
    return false;
  }
  // busy
  if (lhs->busy != rhs->busy) {
    return false;
  }
  // compt
  if (lhs->compt != rhs->compt) {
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
agv_interfaces__msg__PioState__copy(
  const agv_interfaces__msg__PioState * input,
  agv_interfaces__msg__PioState * output)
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
  // station_id
  if (!rosidl_runtime_c__String__copy(
      &(input->station_id), &(output->station_id)))
  {
    return false;
  }
  // valid
  output->valid = input->valid;
  // es_ok
  output->es_ok = input->es_ok;
  // ho_avbl
  output->ho_avbl = input->ho_avbl;
  // l_req
  output->l_req = input->l_req;
  // u_req
  output->u_req = input->u_req;
  // ready
  output->ready = input->ready;
  // tr_req
  output->tr_req = input->tr_req;
  // busy
  output->busy = input->busy;
  // compt
  output->compt = input->compt;
  // detail
  if (!rosidl_runtime_c__String__copy(
      &(input->detail), &(output->detail)))
  {
    return false;
  }
  return true;
}

agv_interfaces__msg__PioState *
agv_interfaces__msg__PioState__create(void)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__PioState * msg = (agv_interfaces__msg__PioState *)allocator.allocate(sizeof(agv_interfaces__msg__PioState), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(agv_interfaces__msg__PioState));
  bool success = agv_interfaces__msg__PioState__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
agv_interfaces__msg__PioState__destroy(agv_interfaces__msg__PioState * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    agv_interfaces__msg__PioState__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
agv_interfaces__msg__PioState__Sequence__init(agv_interfaces__msg__PioState__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__PioState * data = NULL;

  if (size) {
    if (size > SIZE_MAX / sizeof(agv_interfaces__msg__PioState)) {
      return false;
    }
    data = (agv_interfaces__msg__PioState *)allocator.zero_allocate(size, sizeof(agv_interfaces__msg__PioState), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = agv_interfaces__msg__PioState__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        agv_interfaces__msg__PioState__fini(&data[i - 1]);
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
agv_interfaces__msg__PioState__Sequence__fini(agv_interfaces__msg__PioState__Sequence * array)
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
      agv_interfaces__msg__PioState__fini(&array->data[i]);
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

agv_interfaces__msg__PioState__Sequence *
agv_interfaces__msg__PioState__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__PioState__Sequence * array = (agv_interfaces__msg__PioState__Sequence *)allocator.allocate(sizeof(agv_interfaces__msg__PioState__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = agv_interfaces__msg__PioState__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
agv_interfaces__msg__PioState__Sequence__destroy(agv_interfaces__msg__PioState__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    agv_interfaces__msg__PioState__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
agv_interfaces__msg__PioState__Sequence__are_equal(const agv_interfaces__msg__PioState__Sequence * lhs, const agv_interfaces__msg__PioState__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!agv_interfaces__msg__PioState__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
agv_interfaces__msg__PioState__Sequence__copy(
  const agv_interfaces__msg__PioState__Sequence * input,
  agv_interfaces__msg__PioState__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    if (input->size > SIZE_MAX / sizeof(agv_interfaces__msg__PioState)) {
      return false;
    }
    const size_t allocation_size =
      input->size * sizeof(agv_interfaces__msg__PioState);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    agv_interfaces__msg__PioState * data =
      (agv_interfaces__msg__PioState *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!agv_interfaces__msg__PioState__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          agv_interfaces__msg__PioState__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!agv_interfaces__msg__PioState__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
