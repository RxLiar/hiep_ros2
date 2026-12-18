// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from agv_interfaces:msg/ConfigInfo.idl
// generated code does not contain a copyright notice
#include "agv_interfaces/msg/detail/config_info__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `loaded_at`
#include "builtin_interfaces/msg/detail/time__functions.h"
// Member `schema_version`
// Member `model`
// Member `robot_name`
// Member `config_version`
// Member `config_hash`
// Member `warnings`
#include "rosidl_runtime_c/string_functions.h"

bool
agv_interfaces__msg__ConfigInfo__init(agv_interfaces__msg__ConfigInfo * msg)
{
  if (!msg) {
    return false;
  }
  // loaded_at
  if (!builtin_interfaces__msg__Time__init(&msg->loaded_at)) {
    agv_interfaces__msg__ConfigInfo__fini(msg);
    return false;
  }
  // schema_version
  if (!rosidl_runtime_c__String__init(&msg->schema_version)) {
    agv_interfaces__msg__ConfigInfo__fini(msg);
    return false;
  }
  // model
  if (!rosidl_runtime_c__String__init(&msg->model)) {
    agv_interfaces__msg__ConfigInfo__fini(msg);
    return false;
  }
  // robot_name
  if (!rosidl_runtime_c__String__init(&msg->robot_name)) {
    agv_interfaces__msg__ConfigInfo__fini(msg);
    return false;
  }
  // config_version
  if (!rosidl_runtime_c__String__init(&msg->config_version)) {
    agv_interfaces__msg__ConfigInfo__fini(msg);
    return false;
  }
  // config_hash
  if (!rosidl_runtime_c__String__init(&msg->config_hash)) {
    agv_interfaces__msg__ConfigInfo__fini(msg);
    return false;
  }
  // sources_verified
  // warnings
  if (!rosidl_runtime_c__String__Sequence__init(&msg->warnings, 0)) {
    agv_interfaces__msg__ConfigInfo__fini(msg);
    return false;
  }
  return true;
}

void
agv_interfaces__msg__ConfigInfo__fini(agv_interfaces__msg__ConfigInfo * msg)
{
  if (!msg) {
    return;
  }
  // loaded_at
  builtin_interfaces__msg__Time__fini(&msg->loaded_at);
  // schema_version
  rosidl_runtime_c__String__fini(&msg->schema_version);
  // model
  rosidl_runtime_c__String__fini(&msg->model);
  // robot_name
  rosidl_runtime_c__String__fini(&msg->robot_name);
  // config_version
  rosidl_runtime_c__String__fini(&msg->config_version);
  // config_hash
  rosidl_runtime_c__String__fini(&msg->config_hash);
  // sources_verified
  // warnings
  rosidl_runtime_c__String__Sequence__fini(&msg->warnings);
}

bool
agv_interfaces__msg__ConfigInfo__are_equal(const agv_interfaces__msg__ConfigInfo * lhs, const agv_interfaces__msg__ConfigInfo * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // loaded_at
  if (!builtin_interfaces__msg__Time__are_equal(
      &(lhs->loaded_at), &(rhs->loaded_at)))
  {
    return false;
  }
  // schema_version
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->schema_version), &(rhs->schema_version)))
  {
    return false;
  }
  // model
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->model), &(rhs->model)))
  {
    return false;
  }
  // robot_name
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->robot_name), &(rhs->robot_name)))
  {
    return false;
  }
  // config_version
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->config_version), &(rhs->config_version)))
  {
    return false;
  }
  // config_hash
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->config_hash), &(rhs->config_hash)))
  {
    return false;
  }
  // sources_verified
  if (lhs->sources_verified != rhs->sources_verified) {
    return false;
  }
  // warnings
  if (!rosidl_runtime_c__String__Sequence__are_equal(
      &(lhs->warnings), &(rhs->warnings)))
  {
    return false;
  }
  return true;
}

bool
agv_interfaces__msg__ConfigInfo__copy(
  const agv_interfaces__msg__ConfigInfo * input,
  agv_interfaces__msg__ConfigInfo * output)
{
  if (!input || !output) {
    return false;
  }
  // loaded_at
  if (!builtin_interfaces__msg__Time__copy(
      &(input->loaded_at), &(output->loaded_at)))
  {
    return false;
  }
  // schema_version
  if (!rosidl_runtime_c__String__copy(
      &(input->schema_version), &(output->schema_version)))
  {
    return false;
  }
  // model
  if (!rosidl_runtime_c__String__copy(
      &(input->model), &(output->model)))
  {
    return false;
  }
  // robot_name
  if (!rosidl_runtime_c__String__copy(
      &(input->robot_name), &(output->robot_name)))
  {
    return false;
  }
  // config_version
  if (!rosidl_runtime_c__String__copy(
      &(input->config_version), &(output->config_version)))
  {
    return false;
  }
  // config_hash
  if (!rosidl_runtime_c__String__copy(
      &(input->config_hash), &(output->config_hash)))
  {
    return false;
  }
  // sources_verified
  output->sources_verified = input->sources_verified;
  // warnings
  if (!rosidl_runtime_c__String__Sequence__copy(
      &(input->warnings), &(output->warnings)))
  {
    return false;
  }
  return true;
}

agv_interfaces__msg__ConfigInfo *
agv_interfaces__msg__ConfigInfo__create(void)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__ConfigInfo * msg = (agv_interfaces__msg__ConfigInfo *)allocator.allocate(sizeof(agv_interfaces__msg__ConfigInfo), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(agv_interfaces__msg__ConfigInfo));
  bool success = agv_interfaces__msg__ConfigInfo__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
agv_interfaces__msg__ConfigInfo__destroy(agv_interfaces__msg__ConfigInfo * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    agv_interfaces__msg__ConfigInfo__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
agv_interfaces__msg__ConfigInfo__Sequence__init(agv_interfaces__msg__ConfigInfo__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__ConfigInfo * data = NULL;

  if (size) {
    if (size > SIZE_MAX / sizeof(agv_interfaces__msg__ConfigInfo)) {
      return false;
    }
    data = (agv_interfaces__msg__ConfigInfo *)allocator.zero_allocate(size, sizeof(agv_interfaces__msg__ConfigInfo), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = agv_interfaces__msg__ConfigInfo__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        agv_interfaces__msg__ConfigInfo__fini(&data[i - 1]);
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
agv_interfaces__msg__ConfigInfo__Sequence__fini(agv_interfaces__msg__ConfigInfo__Sequence * array)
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
      agv_interfaces__msg__ConfigInfo__fini(&array->data[i]);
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

agv_interfaces__msg__ConfigInfo__Sequence *
agv_interfaces__msg__ConfigInfo__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__msg__ConfigInfo__Sequence * array = (agv_interfaces__msg__ConfigInfo__Sequence *)allocator.allocate(sizeof(agv_interfaces__msg__ConfigInfo__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = agv_interfaces__msg__ConfigInfo__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
agv_interfaces__msg__ConfigInfo__Sequence__destroy(agv_interfaces__msg__ConfigInfo__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    agv_interfaces__msg__ConfigInfo__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
agv_interfaces__msg__ConfigInfo__Sequence__are_equal(const agv_interfaces__msg__ConfigInfo__Sequence * lhs, const agv_interfaces__msg__ConfigInfo__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!agv_interfaces__msg__ConfigInfo__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
agv_interfaces__msg__ConfigInfo__Sequence__copy(
  const agv_interfaces__msg__ConfigInfo__Sequence * input,
  agv_interfaces__msg__ConfigInfo__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    if (input->size > SIZE_MAX / sizeof(agv_interfaces__msg__ConfigInfo)) {
      return false;
    }
    const size_t allocation_size =
      input->size * sizeof(agv_interfaces__msg__ConfigInfo);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    agv_interfaces__msg__ConfigInfo * data =
      (agv_interfaces__msg__ConfigInfo *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!agv_interfaces__msg__ConfigInfo__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          agv_interfaces__msg__ConfigInfo__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!agv_interfaces__msg__ConfigInfo__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
