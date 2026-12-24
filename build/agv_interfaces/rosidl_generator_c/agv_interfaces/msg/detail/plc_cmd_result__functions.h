// generated from rosidl_generator_c/resource/idl__functions.h.em
// with input from agv_interfaces:msg/PlcCmdResult.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/msg/plc_cmd_result.h"


#ifndef AGV_INTERFACES__MSG__DETAIL__PLC_CMD_RESULT__FUNCTIONS_H_
#define AGV_INTERFACES__MSG__DETAIL__PLC_CMD_RESULT__FUNCTIONS_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stdlib.h>

#include "rosidl_runtime_c/action_type_support_struct.h"
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rosidl_runtime_c/service_type_support_struct.h"
#include "rosidl_runtime_c/type_description/type_description__struct.h"
#include "rosidl_runtime_c/type_description/type_source__struct.h"
#include "rosidl_runtime_c/type_hash.h"
#include "rosidl_runtime_c/visibility_control.h"
#include "agv_interfaces/msg/rosidl_generator_c__visibility_control.h"

#include "agv_interfaces/msg/detail/plc_cmd_result__struct.h"

/// Initialize msg/PlcCmdResult message.
/**
 * If the init function is called twice for the same message without
 * calling fini inbetween previously allocated memory will be leaked.
 * \param[in,out] msg The previously allocated message pointer.
 * Fields without a default value will not be initialized by this function.
 * You might want to call memset(msg, 0, sizeof(
 * agv_interfaces__msg__PlcCmdResult
 * )) before or use
 * agv_interfaces__msg__PlcCmdResult__create()
 * to allocate and initialize the message.
 * \return true if initialization was successful, otherwise false
 */
ROSIDL_GENERATOR_C_PUBLIC_agv_interfaces
bool
agv_interfaces__msg__PlcCmdResult__init(agv_interfaces__msg__PlcCmdResult * msg);

/// Finalize msg/PlcCmdResult message.
/**
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_agv_interfaces
void
agv_interfaces__msg__PlcCmdResult__fini(agv_interfaces__msg__PlcCmdResult * msg);

/// Create msg/PlcCmdResult message.
/**
 * It allocates the memory for the message, sets the memory to zero, and
 * calls
 * agv_interfaces__msg__PlcCmdResult__init().
 * \return The pointer to the initialized message if successful,
 * otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_agv_interfaces
agv_interfaces__msg__PlcCmdResult *
agv_interfaces__msg__PlcCmdResult__create(void);

/// Destroy msg/PlcCmdResult message.
/**
 * It calls
 * agv_interfaces__msg__PlcCmdResult__fini()
 * and frees the memory of the message.
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_agv_interfaces
void
agv_interfaces__msg__PlcCmdResult__destroy(agv_interfaces__msg__PlcCmdResult * msg);

/// Check for msg/PlcCmdResult message equality.
/**
 * \param[in] lhs The message on the left hand size of the equality operator.
 * \param[in] rhs The message on the right hand size of the equality operator.
 * \return true if messages are equal, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_agv_interfaces
bool
agv_interfaces__msg__PlcCmdResult__are_equal(const agv_interfaces__msg__PlcCmdResult * lhs, const agv_interfaces__msg__PlcCmdResult * rhs);

/// Copy a msg/PlcCmdResult message.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source message pointer.
 * \param[out] output The target message pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer is null
 *   or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_agv_interfaces
bool
agv_interfaces__msg__PlcCmdResult__copy(
  const agv_interfaces__msg__PlcCmdResult * input,
  agv_interfaces__msg__PlcCmdResult * output);

/// Retrieve pointer to the hash of the description of this type.
ROSIDL_GENERATOR_C_PUBLIC_agv_interfaces
const rosidl_type_hash_t *
agv_interfaces__msg__PlcCmdResult__get_type_hash(
  const rosidl_message_type_support_t * type_support);

/// Retrieve pointer to the description of this type.
ROSIDL_GENERATOR_C_PUBLIC_agv_interfaces
const rosidl_runtime_c__type_description__TypeDescription *
agv_interfaces__msg__PlcCmdResult__get_type_description(
  const rosidl_message_type_support_t * type_support);

/// Retrieve pointer to the single raw source text that defined this type.
ROSIDL_GENERATOR_C_PUBLIC_agv_interfaces
const rosidl_runtime_c__type_description__TypeSource *
agv_interfaces__msg__PlcCmdResult__get_individual_type_description_source(
  const rosidl_message_type_support_t * type_support);

/// Retrieve pointer to the recursive raw sources that defined the description of this type.
ROSIDL_GENERATOR_C_PUBLIC_agv_interfaces
const rosidl_runtime_c__type_description__TypeSource__Sequence *
agv_interfaces__msg__PlcCmdResult__get_type_description_sources(
  const rosidl_message_type_support_t * type_support);

/// Initialize array of msg/PlcCmdResult messages.
/**
 * It allocates the memory for the number of elements and calls
 * agv_interfaces__msg__PlcCmdResult__init()
 * for each element of the array.
 * \param[in,out] array The allocated array pointer.
 * \param[in] size The size / capacity of the array.
 * \return true if initialization was successful, otherwise false
 * If the array pointer is valid and the size is zero it is guaranteed
 # to return true.
 */
ROSIDL_GENERATOR_C_PUBLIC_agv_interfaces
bool
agv_interfaces__msg__PlcCmdResult__Sequence__init(agv_interfaces__msg__PlcCmdResult__Sequence * array, size_t size);

/// Finalize array of msg/PlcCmdResult messages.
/**
 * It calls
 * agv_interfaces__msg__PlcCmdResult__fini()
 * for each element of the array and frees the memory for the number of
 * elements.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_agv_interfaces
void
agv_interfaces__msg__PlcCmdResult__Sequence__fini(agv_interfaces__msg__PlcCmdResult__Sequence * array);

/// Create array of msg/PlcCmdResult messages.
/**
 * It allocates the memory for the array and calls
 * agv_interfaces__msg__PlcCmdResult__Sequence__init().
 * \param[in] size The size / capacity of the array.
 * \return The pointer to the initialized array if successful, otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_agv_interfaces
agv_interfaces__msg__PlcCmdResult__Sequence *
agv_interfaces__msg__PlcCmdResult__Sequence__create(size_t size);

/// Destroy array of msg/PlcCmdResult messages.
/**
 * It calls
 * agv_interfaces__msg__PlcCmdResult__Sequence__fini()
 * on the array,
 * and frees the memory of the array.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_agv_interfaces
void
agv_interfaces__msg__PlcCmdResult__Sequence__destroy(agv_interfaces__msg__PlcCmdResult__Sequence * array);

/// Check for msg/PlcCmdResult message array equality.
/**
 * \param[in] lhs The message array on the left hand size of the equality operator.
 * \param[in] rhs The message array on the right hand size of the equality operator.
 * \return true if message arrays are equal in size and content, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_agv_interfaces
bool
agv_interfaces__msg__PlcCmdResult__Sequence__are_equal(const agv_interfaces__msg__PlcCmdResult__Sequence * lhs, const agv_interfaces__msg__PlcCmdResult__Sequence * rhs);

/// Copy an array of msg/PlcCmdResult messages.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source array pointer.
 * \param[out] output The target array pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer
 *   is null or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_agv_interfaces
bool
agv_interfaces__msg__PlcCmdResult__Sequence__copy(
  const agv_interfaces__msg__PlcCmdResult__Sequence * input,
  agv_interfaces__msg__PlcCmdResult__Sequence * output);

#ifdef __cplusplus
}
#endif

#endif  // AGV_INTERFACES__MSG__DETAIL__PLC_CMD_RESULT__FUNCTIONS_H_
