// generated from rosidl_generator_c/resource/idl__description.c.em
// with input from agv_interfaces:msg/ActiveErrors.idl
// generated code does not contain a copyright notice

#include "agv_interfaces/msg/detail/active_errors__functions.h"

ROSIDL_GENERATOR_C_PUBLIC_agv_interfaces
const rosidl_type_hash_t *
agv_interfaces__msg__ActiveErrors__get_type_hash(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_type_hash_t hash = {1, {
      0x2f, 0x88, 0xd3, 0xed, 0x92, 0xa7, 0xa7, 0x0e,
      0x51, 0x5d, 0x99, 0x3d, 0x4e, 0x5e, 0x6a, 0x7b,
      0x2f, 0x40, 0x83, 0xae, 0x28, 0x5f, 0x7f, 0x52,
      0x7b, 0xe9, 0x33, 0xe0, 0x98, 0x33, 0x11, 0x47,
    }};
  return &hash;
}

#include <assert.h>
#include <string.h>

// Include directives for referenced types
#include "builtin_interfaces/msg/detail/time__functions.h"
#include "std_msgs/msg/detail/header__functions.h"
#include "agv_interfaces/msg/detail/error_event__functions.h"

// Hashes for external referenced types
#ifndef NDEBUG
static const rosidl_type_hash_t agv_interfaces__msg__ErrorEvent__EXPECTED_HASH = {1, {
    0xcb, 0x65, 0x9e, 0x84, 0x28, 0x59, 0x9e, 0x04,
    0x61, 0x89, 0xe4, 0xec, 0x3a, 0x9c, 0x9a, 0xcb,
    0xee, 0x78, 0x96, 0x89, 0xa5, 0x7b, 0xbc, 0x88,
    0x98, 0x0c, 0x89, 0x7b, 0x4d, 0xd8, 0x87, 0x01,
  }};
static const rosidl_type_hash_t builtin_interfaces__msg__Time__EXPECTED_HASH = {1, {
    0xb1, 0x06, 0x23, 0x5e, 0x25, 0xa4, 0xc5, 0xed,
    0x35, 0x09, 0x8a, 0xa0, 0xa6, 0x1a, 0x3e, 0xe9,
    0xc9, 0xb1, 0x8d, 0x19, 0x7f, 0x39, 0x8b, 0x0e,
    0x42, 0x06, 0xce, 0xa9, 0xac, 0xf9, 0xc1, 0x97,
  }};
static const rosidl_type_hash_t std_msgs__msg__Header__EXPECTED_HASH = {1, {
    0xf4, 0x9f, 0xb3, 0xae, 0x2c, 0xf0, 0x70, 0xf7,
    0x93, 0x64, 0x5f, 0xf7, 0x49, 0x68, 0x3a, 0xc6,
    0xb0, 0x62, 0x03, 0xe4, 0x1c, 0x89, 0x1e, 0x17,
    0x70, 0x1b, 0x1c, 0xb5, 0x97, 0xce, 0x6a, 0x01,
  }};
#endif

static char agv_interfaces__msg__ActiveErrors__TYPE_NAME[] = "agv_interfaces/msg/ActiveErrors";
static char agv_interfaces__msg__ErrorEvent__TYPE_NAME[] = "agv_interfaces/msg/ErrorEvent";
static char builtin_interfaces__msg__Time__TYPE_NAME[] = "builtin_interfaces/msg/Time";
static char std_msgs__msg__Header__TYPE_NAME[] = "std_msgs/msg/Header";

// Define type names, field names, and default values
static char agv_interfaces__msg__ActiveErrors__FIELD_NAME__header[] = "header";
static char agv_interfaces__msg__ActiveErrors__FIELD_NAME__errors[] = "errors";

static rosidl_runtime_c__type_description__Field agv_interfaces__msg__ActiveErrors__FIELDS[] = {
  {
    {agv_interfaces__msg__ActiveErrors__FIELD_NAME__header, 6, 6},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_NESTED_TYPE,
      0,
      0,
      {std_msgs__msg__Header__TYPE_NAME, 19, 19},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__ActiveErrors__FIELD_NAME__errors, 6, 6},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_NESTED_TYPE_UNBOUNDED_SEQUENCE,
      0,
      0,
      {agv_interfaces__msg__ErrorEvent__TYPE_NAME, 29, 29},
    },
    {NULL, 0, 0},
  },
};

static rosidl_runtime_c__type_description__IndividualTypeDescription agv_interfaces__msg__ActiveErrors__REFERENCED_TYPE_DESCRIPTIONS[] = {
  {
    {agv_interfaces__msg__ErrorEvent__TYPE_NAME, 29, 29},
    {NULL, 0, 0},
  },
  {
    {builtin_interfaces__msg__Time__TYPE_NAME, 27, 27},
    {NULL, 0, 0},
  },
  {
    {std_msgs__msg__Header__TYPE_NAME, 19, 19},
    {NULL, 0, 0},
  },
};

const rosidl_runtime_c__type_description__TypeDescription *
agv_interfaces__msg__ActiveErrors__get_type_description(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static bool constructed = false;
  static const rosidl_runtime_c__type_description__TypeDescription description = {
    {
      {agv_interfaces__msg__ActiveErrors__TYPE_NAME, 31, 31},
      {agv_interfaces__msg__ActiveErrors__FIELDS, 2, 2},
    },
    {agv_interfaces__msg__ActiveErrors__REFERENCED_TYPE_DESCRIPTIONS, 3, 3},
  };
  if (!constructed) {
    assert(0 == memcmp(&agv_interfaces__msg__ErrorEvent__EXPECTED_HASH, agv_interfaces__msg__ErrorEvent__get_type_hash(NULL), sizeof(rosidl_type_hash_t)));
    description.referenced_type_descriptions.data[0].fields = agv_interfaces__msg__ErrorEvent__get_type_description(NULL)->type_description.fields;
    assert(0 == memcmp(&builtin_interfaces__msg__Time__EXPECTED_HASH, builtin_interfaces__msg__Time__get_type_hash(NULL), sizeof(rosidl_type_hash_t)));
    description.referenced_type_descriptions.data[1].fields = builtin_interfaces__msg__Time__get_type_description(NULL)->type_description.fields;
    assert(0 == memcmp(&std_msgs__msg__Header__EXPECTED_HASH, std_msgs__msg__Header__get_type_hash(NULL), sizeof(rosidl_type_hash_t)));
    description.referenced_type_descriptions.data[2].fields = std_msgs__msg__Header__get_type_description(NULL)->type_description.fields;
    constructed = true;
  }
  return &description;
}

static char toplevel_type_raw_source[] =
  "# Everything that is switched on right now. Latched topic /agv/errors/active.\n"
  "std_msgs/Header header\n"
  "agv_interfaces/ErrorEvent[] errors";

static char msg_encoding[] = "msg";

// Define all individual source functions

const rosidl_runtime_c__type_description__TypeSource *
agv_interfaces__msg__ActiveErrors__get_individual_type_description_source(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static const rosidl_runtime_c__type_description__TypeSource source = {
    {agv_interfaces__msg__ActiveErrors__TYPE_NAME, 31, 31},
    {msg_encoding, 3, 3},
    {toplevel_type_raw_source, 136, 136},
  };
  return &source;
}

const rosidl_runtime_c__type_description__TypeSource__Sequence *
agv_interfaces__msg__ActiveErrors__get_type_description_sources(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_runtime_c__type_description__TypeSource sources[4];
  static const rosidl_runtime_c__type_description__TypeSource__Sequence source_sequence = {sources, 4, 4};
  static bool constructed = false;
  if (!constructed) {
    sources[0] = *agv_interfaces__msg__ActiveErrors__get_individual_type_description_source(NULL),
    sources[1] = *agv_interfaces__msg__ErrorEvent__get_individual_type_description_source(NULL);
    sources[2] = *builtin_interfaces__msg__Time__get_individual_type_description_source(NULL);
    sources[3] = *std_msgs__msg__Header__get_individual_type_description_source(NULL);
    constructed = true;
  }
  return &source_sequence;
}
