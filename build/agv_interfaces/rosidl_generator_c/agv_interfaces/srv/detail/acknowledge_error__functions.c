// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from agv_interfaces:srv/AcknowledgeError.idl
// generated code does not contain a copyright notice
#include "agv_interfaces/srv/detail/acknowledge_error__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"

// Include directives for member types
// Member `code`
// Member `operator_name`
#include "rosidl_runtime_c/string_functions.h"

bool
agv_interfaces__srv__AcknowledgeError_Request__init(agv_interfaces__srv__AcknowledgeError_Request * msg)
{
  if (!msg) {
    return false;
  }
  // code
  if (!rosidl_runtime_c__String__init(&msg->code)) {
    agv_interfaces__srv__AcknowledgeError_Request__fini(msg);
    return false;
  }
  // operator_name
  if (!rosidl_runtime_c__String__init(&msg->operator_name)) {
    agv_interfaces__srv__AcknowledgeError_Request__fini(msg);
    return false;
  }
  return true;
}

void
agv_interfaces__srv__AcknowledgeError_Request__fini(agv_interfaces__srv__AcknowledgeError_Request * msg)
{
  if (!msg) {
    return;
  }
  // code
  rosidl_runtime_c__String__fini(&msg->code);
  // operator_name
  rosidl_runtime_c__String__fini(&msg->operator_name);
}

bool
agv_interfaces__srv__AcknowledgeError_Request__are_equal(const agv_interfaces__srv__AcknowledgeError_Request * lhs, const agv_interfaces__srv__AcknowledgeError_Request * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // code
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->code), &(rhs->code)))
  {
    return false;
  }
  // operator_name
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->operator_name), &(rhs->operator_name)))
  {
    return false;
  }
  return true;
}

bool
agv_interfaces__srv__AcknowledgeError_Request__copy(
  const agv_interfaces__srv__AcknowledgeError_Request * input,
  agv_interfaces__srv__AcknowledgeError_Request * output)
{
  if (!input || !output) {
    return false;
  }
  // code
  if (!rosidl_runtime_c__String__copy(
      &(input->code), &(output->code)))
  {
    return false;
  }
  // operator_name
  if (!rosidl_runtime_c__String__copy(
      &(input->operator_name), &(output->operator_name)))
  {
    return false;
  }
  return true;
}

agv_interfaces__srv__AcknowledgeError_Request *
agv_interfaces__srv__AcknowledgeError_Request__create(void)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__srv__AcknowledgeError_Request * msg = (agv_interfaces__srv__AcknowledgeError_Request *)allocator.allocate(sizeof(agv_interfaces__srv__AcknowledgeError_Request), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(agv_interfaces__srv__AcknowledgeError_Request));
  bool success = agv_interfaces__srv__AcknowledgeError_Request__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
agv_interfaces__srv__AcknowledgeError_Request__destroy(agv_interfaces__srv__AcknowledgeError_Request * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    agv_interfaces__srv__AcknowledgeError_Request__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
agv_interfaces__srv__AcknowledgeError_Request__Sequence__init(agv_interfaces__srv__AcknowledgeError_Request__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__srv__AcknowledgeError_Request * data = NULL;

  if (size) {
    if (size > SIZE_MAX / sizeof(agv_interfaces__srv__AcknowledgeError_Request)) {
      return false;
    }
    data = (agv_interfaces__srv__AcknowledgeError_Request *)allocator.zero_allocate(size, sizeof(agv_interfaces__srv__AcknowledgeError_Request), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = agv_interfaces__srv__AcknowledgeError_Request__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        agv_interfaces__srv__AcknowledgeError_Request__fini(&data[i - 1]);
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
agv_interfaces__srv__AcknowledgeError_Request__Sequence__fini(agv_interfaces__srv__AcknowledgeError_Request__Sequence * array)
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
      agv_interfaces__srv__AcknowledgeError_Request__fini(&array->data[i]);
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

agv_interfaces__srv__AcknowledgeError_Request__Sequence *
agv_interfaces__srv__AcknowledgeError_Request__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__srv__AcknowledgeError_Request__Sequence * array = (agv_interfaces__srv__AcknowledgeError_Request__Sequence *)allocator.allocate(sizeof(agv_interfaces__srv__AcknowledgeError_Request__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = agv_interfaces__srv__AcknowledgeError_Request__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
agv_interfaces__srv__AcknowledgeError_Request__Sequence__destroy(agv_interfaces__srv__AcknowledgeError_Request__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    agv_interfaces__srv__AcknowledgeError_Request__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
agv_interfaces__srv__AcknowledgeError_Request__Sequence__are_equal(const agv_interfaces__srv__AcknowledgeError_Request__Sequence * lhs, const agv_interfaces__srv__AcknowledgeError_Request__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!agv_interfaces__srv__AcknowledgeError_Request__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
agv_interfaces__srv__AcknowledgeError_Request__Sequence__copy(
  const agv_interfaces__srv__AcknowledgeError_Request__Sequence * input,
  agv_interfaces__srv__AcknowledgeError_Request__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    if (input->size > SIZE_MAX / sizeof(agv_interfaces__srv__AcknowledgeError_Request)) {
      return false;
    }
    const size_t allocation_size =
      input->size * sizeof(agv_interfaces__srv__AcknowledgeError_Request);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    agv_interfaces__srv__AcknowledgeError_Request * data =
      (agv_interfaces__srv__AcknowledgeError_Request *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!agv_interfaces__srv__AcknowledgeError_Request__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          agv_interfaces__srv__AcknowledgeError_Request__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!agv_interfaces__srv__AcknowledgeError_Request__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}


// Include directives for member types
// Member `reason`
// already included above
// #include "rosidl_runtime_c/string_functions.h"

bool
agv_interfaces__srv__AcknowledgeError_Response__init(agv_interfaces__srv__AcknowledgeError_Response * msg)
{
  if (!msg) {
    return false;
  }
  // accepted
  // reason
  if (!rosidl_runtime_c__String__init(&msg->reason)) {
    agv_interfaces__srv__AcknowledgeError_Response__fini(msg);
    return false;
  }
  return true;
}

void
agv_interfaces__srv__AcknowledgeError_Response__fini(agv_interfaces__srv__AcknowledgeError_Response * msg)
{
  if (!msg) {
    return;
  }
  // accepted
  // reason
  rosidl_runtime_c__String__fini(&msg->reason);
}

bool
agv_interfaces__srv__AcknowledgeError_Response__are_equal(const agv_interfaces__srv__AcknowledgeError_Response * lhs, const agv_interfaces__srv__AcknowledgeError_Response * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // accepted
  if (lhs->accepted != rhs->accepted) {
    return false;
  }
  // reason
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->reason), &(rhs->reason)))
  {
    return false;
  }
  return true;
}

bool
agv_interfaces__srv__AcknowledgeError_Response__copy(
  const agv_interfaces__srv__AcknowledgeError_Response * input,
  agv_interfaces__srv__AcknowledgeError_Response * output)
{
  if (!input || !output) {
    return false;
  }
  // accepted
  output->accepted = input->accepted;
  // reason
  if (!rosidl_runtime_c__String__copy(
      &(input->reason), &(output->reason)))
  {
    return false;
  }
  return true;
}

agv_interfaces__srv__AcknowledgeError_Response *
agv_interfaces__srv__AcknowledgeError_Response__create(void)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__srv__AcknowledgeError_Response * msg = (agv_interfaces__srv__AcknowledgeError_Response *)allocator.allocate(sizeof(agv_interfaces__srv__AcknowledgeError_Response), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(agv_interfaces__srv__AcknowledgeError_Response));
  bool success = agv_interfaces__srv__AcknowledgeError_Response__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
agv_interfaces__srv__AcknowledgeError_Response__destroy(agv_interfaces__srv__AcknowledgeError_Response * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    agv_interfaces__srv__AcknowledgeError_Response__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
agv_interfaces__srv__AcknowledgeError_Response__Sequence__init(agv_interfaces__srv__AcknowledgeError_Response__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__srv__AcknowledgeError_Response * data = NULL;

  if (size) {
    if (size > SIZE_MAX / sizeof(agv_interfaces__srv__AcknowledgeError_Response)) {
      return false;
    }
    data = (agv_interfaces__srv__AcknowledgeError_Response *)allocator.zero_allocate(size, sizeof(agv_interfaces__srv__AcknowledgeError_Response), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = agv_interfaces__srv__AcknowledgeError_Response__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        agv_interfaces__srv__AcknowledgeError_Response__fini(&data[i - 1]);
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
agv_interfaces__srv__AcknowledgeError_Response__Sequence__fini(agv_interfaces__srv__AcknowledgeError_Response__Sequence * array)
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
      agv_interfaces__srv__AcknowledgeError_Response__fini(&array->data[i]);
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

agv_interfaces__srv__AcknowledgeError_Response__Sequence *
agv_interfaces__srv__AcknowledgeError_Response__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__srv__AcknowledgeError_Response__Sequence * array = (agv_interfaces__srv__AcknowledgeError_Response__Sequence *)allocator.allocate(sizeof(agv_interfaces__srv__AcknowledgeError_Response__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = agv_interfaces__srv__AcknowledgeError_Response__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
agv_interfaces__srv__AcknowledgeError_Response__Sequence__destroy(agv_interfaces__srv__AcknowledgeError_Response__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    agv_interfaces__srv__AcknowledgeError_Response__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
agv_interfaces__srv__AcknowledgeError_Response__Sequence__are_equal(const agv_interfaces__srv__AcknowledgeError_Response__Sequence * lhs, const agv_interfaces__srv__AcknowledgeError_Response__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!agv_interfaces__srv__AcknowledgeError_Response__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
agv_interfaces__srv__AcknowledgeError_Response__Sequence__copy(
  const agv_interfaces__srv__AcknowledgeError_Response__Sequence * input,
  agv_interfaces__srv__AcknowledgeError_Response__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    if (input->size > SIZE_MAX / sizeof(agv_interfaces__srv__AcknowledgeError_Response)) {
      return false;
    }
    const size_t allocation_size =
      input->size * sizeof(agv_interfaces__srv__AcknowledgeError_Response);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    agv_interfaces__srv__AcknowledgeError_Response * data =
      (agv_interfaces__srv__AcknowledgeError_Response *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!agv_interfaces__srv__AcknowledgeError_Response__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          agv_interfaces__srv__AcknowledgeError_Response__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!agv_interfaces__srv__AcknowledgeError_Response__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}


// Include directives for member types
// Member `info`
#include "service_msgs/msg/detail/service_event_info__functions.h"
// Member `request`
// Member `response`
// already included above
// #include "agv_interfaces/srv/detail/acknowledge_error__functions.h"

bool
agv_interfaces__srv__AcknowledgeError_Event__init(agv_interfaces__srv__AcknowledgeError_Event * msg)
{
  if (!msg) {
    return false;
  }
  // info
  if (!service_msgs__msg__ServiceEventInfo__init(&msg->info)) {
    agv_interfaces__srv__AcknowledgeError_Event__fini(msg);
    return false;
  }
  // request
  if (!agv_interfaces__srv__AcknowledgeError_Request__Sequence__init(&msg->request, 0)) {
    agv_interfaces__srv__AcknowledgeError_Event__fini(msg);
    return false;
  }
  // response
  if (!agv_interfaces__srv__AcknowledgeError_Response__Sequence__init(&msg->response, 0)) {
    agv_interfaces__srv__AcknowledgeError_Event__fini(msg);
    return false;
  }
  return true;
}

void
agv_interfaces__srv__AcknowledgeError_Event__fini(agv_interfaces__srv__AcknowledgeError_Event * msg)
{
  if (!msg) {
    return;
  }
  // info
  service_msgs__msg__ServiceEventInfo__fini(&msg->info);
  // request
  agv_interfaces__srv__AcknowledgeError_Request__Sequence__fini(&msg->request);
  // response
  agv_interfaces__srv__AcknowledgeError_Response__Sequence__fini(&msg->response);
}

bool
agv_interfaces__srv__AcknowledgeError_Event__are_equal(const agv_interfaces__srv__AcknowledgeError_Event * lhs, const agv_interfaces__srv__AcknowledgeError_Event * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // info
  if (!service_msgs__msg__ServiceEventInfo__are_equal(
      &(lhs->info), &(rhs->info)))
  {
    return false;
  }
  // request
  if (!agv_interfaces__srv__AcknowledgeError_Request__Sequence__are_equal(
      &(lhs->request), &(rhs->request)))
  {
    return false;
  }
  // response
  if (!agv_interfaces__srv__AcknowledgeError_Response__Sequence__are_equal(
      &(lhs->response), &(rhs->response)))
  {
    return false;
  }
  return true;
}

bool
agv_interfaces__srv__AcknowledgeError_Event__copy(
  const agv_interfaces__srv__AcknowledgeError_Event * input,
  agv_interfaces__srv__AcknowledgeError_Event * output)
{
  if (!input || !output) {
    return false;
  }
  // info
  if (!service_msgs__msg__ServiceEventInfo__copy(
      &(input->info), &(output->info)))
  {
    return false;
  }
  // request
  if (!agv_interfaces__srv__AcknowledgeError_Request__Sequence__copy(
      &(input->request), &(output->request)))
  {
    return false;
  }
  // response
  if (!agv_interfaces__srv__AcknowledgeError_Response__Sequence__copy(
      &(input->response), &(output->response)))
  {
    return false;
  }
  return true;
}

agv_interfaces__srv__AcknowledgeError_Event *
agv_interfaces__srv__AcknowledgeError_Event__create(void)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__srv__AcknowledgeError_Event * msg = (agv_interfaces__srv__AcknowledgeError_Event *)allocator.allocate(sizeof(agv_interfaces__srv__AcknowledgeError_Event), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(agv_interfaces__srv__AcknowledgeError_Event));
  bool success = agv_interfaces__srv__AcknowledgeError_Event__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
agv_interfaces__srv__AcknowledgeError_Event__destroy(agv_interfaces__srv__AcknowledgeError_Event * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    agv_interfaces__srv__AcknowledgeError_Event__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
agv_interfaces__srv__AcknowledgeError_Event__Sequence__init(agv_interfaces__srv__AcknowledgeError_Event__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__srv__AcknowledgeError_Event * data = NULL;

  if (size) {
    if (size > SIZE_MAX / sizeof(agv_interfaces__srv__AcknowledgeError_Event)) {
      return false;
    }
    data = (agv_interfaces__srv__AcknowledgeError_Event *)allocator.zero_allocate(size, sizeof(agv_interfaces__srv__AcknowledgeError_Event), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = agv_interfaces__srv__AcknowledgeError_Event__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        agv_interfaces__srv__AcknowledgeError_Event__fini(&data[i - 1]);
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
agv_interfaces__srv__AcknowledgeError_Event__Sequence__fini(agv_interfaces__srv__AcknowledgeError_Event__Sequence * array)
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
      agv_interfaces__srv__AcknowledgeError_Event__fini(&array->data[i]);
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

agv_interfaces__srv__AcknowledgeError_Event__Sequence *
agv_interfaces__srv__AcknowledgeError_Event__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  agv_interfaces__srv__AcknowledgeError_Event__Sequence * array = (agv_interfaces__srv__AcknowledgeError_Event__Sequence *)allocator.allocate(sizeof(agv_interfaces__srv__AcknowledgeError_Event__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = agv_interfaces__srv__AcknowledgeError_Event__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
agv_interfaces__srv__AcknowledgeError_Event__Sequence__destroy(agv_interfaces__srv__AcknowledgeError_Event__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    agv_interfaces__srv__AcknowledgeError_Event__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
agv_interfaces__srv__AcknowledgeError_Event__Sequence__are_equal(const agv_interfaces__srv__AcknowledgeError_Event__Sequence * lhs, const agv_interfaces__srv__AcknowledgeError_Event__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!agv_interfaces__srv__AcknowledgeError_Event__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
agv_interfaces__srv__AcknowledgeError_Event__Sequence__copy(
  const agv_interfaces__srv__AcknowledgeError_Event__Sequence * input,
  agv_interfaces__srv__AcknowledgeError_Event__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    if (input->size > SIZE_MAX / sizeof(agv_interfaces__srv__AcknowledgeError_Event)) {
      return false;
    }
    const size_t allocation_size =
      input->size * sizeof(agv_interfaces__srv__AcknowledgeError_Event);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    agv_interfaces__srv__AcknowledgeError_Event * data =
      (agv_interfaces__srv__AcknowledgeError_Event *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!agv_interfaces__srv__AcknowledgeError_Event__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          agv_interfaces__srv__AcknowledgeError_Event__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!agv_interfaces__srv__AcknowledgeError_Event__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
