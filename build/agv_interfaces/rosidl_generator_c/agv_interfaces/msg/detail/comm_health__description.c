// generated from rosidl_generator_c/resource/idl__description.c.em
// with input from agv_interfaces:msg/CommHealth.idl
// generated code does not contain a copyright notice

#include "agv_interfaces/msg/detail/comm_health__functions.h"

ROSIDL_GENERATOR_C_PUBLIC_agv_interfaces
const rosidl_type_hash_t *
agv_interfaces__msg__CommHealth__get_type_hash(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_type_hash_t hash = {1, {
      0x2c, 0x0f, 0x09, 0xac, 0x14, 0x2c, 0xd1, 0x86,
      0x26, 0xa7, 0xf3, 0x13, 0x7c, 0x9c, 0xb2, 0x8f,
      0x15, 0xc7, 0x65, 0x80, 0x71, 0x27, 0xc0, 0x9f,
      0x27, 0x6f, 0x07, 0x1b, 0x88, 0xe0, 0x20, 0xd2,
    }};
  return &hash;
}

#include <assert.h>
#include <string.h>

// Include directives for referenced types
#include "agv_interfaces/msg/detail/comm_link__functions.h"
#include "builtin_interfaces/msg/detail/time__functions.h"
#include "std_msgs/msg/detail/header__functions.h"

// Hashes for external referenced types
#ifndef NDEBUG
static const rosidl_type_hash_t agv_interfaces__msg__CommLink__EXPECTED_HASH = {1, {
    0x5a, 0x1a, 0x08, 0x4c, 0x2d, 0xc6, 0x52, 0x08,
    0x84, 0xad, 0x38, 0x28, 0xec, 0xf7, 0x43, 0xfe,
    0xa7, 0xe1, 0x65, 0x55, 0x94, 0x19, 0xf3, 0x41,
    0x8e, 0x51, 0x6f, 0xdd, 0x41, 0xc0, 0x44, 0x1a,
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

static char agv_interfaces__msg__CommHealth__TYPE_NAME[] = "agv_interfaces/msg/CommHealth";
static char agv_interfaces__msg__CommLink__TYPE_NAME[] = "agv_interfaces/msg/CommLink";
static char builtin_interfaces__msg__Time__TYPE_NAME[] = "builtin_interfaces/msg/Time";
static char std_msgs__msg__Header__TYPE_NAME[] = "std_msgs/msg/Header";

// Define type names, field names, and default values
static char agv_interfaces__msg__CommHealth__FIELD_NAME__header[] = "header";
static char agv_interfaces__msg__CommHealth__FIELD_NAME__links[] = "links";

static rosidl_runtime_c__type_description__Field agv_interfaces__msg__CommHealth__FIELDS[] = {
  {
    {agv_interfaces__msg__CommHealth__FIELD_NAME__header, 6, 6},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_NESTED_TYPE,
      0,
      0,
      {std_msgs__msg__Header__TYPE_NAME, 19, 19},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__CommHealth__FIELD_NAME__links, 5, 5},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_NESTED_TYPE_UNBOUNDED_SEQUENCE,
      0,
      0,
      {agv_interfaces__msg__CommLink__TYPE_NAME, 27, 27},
    },
    {NULL, 0, 0},
  },
};

static rosidl_runtime_c__type_description__IndividualTypeDescription agv_interfaces__msg__CommHealth__REFERENCED_TYPE_DESCRIPTIONS[] = {
  {
    {agv_interfaces__msg__CommLink__TYPE_NAME, 27, 27},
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
agv_interfaces__msg__CommHealth__get_type_description(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static bool constructed = false;
  static const rosidl_runtime_c__type_description__TypeDescription description = {
    {
      {agv_interfaces__msg__CommHealth__TYPE_NAME, 29, 29},
      {agv_interfaces__msg__CommHealth__FIELDS, 2, 2},
    },
    {agv_interfaces__msg__CommHealth__REFERENCED_TYPE_DESCRIPTIONS, 3, 3},
  };
  if (!constructed) {
    assert(0 == memcmp(&agv_interfaces__msg__CommLink__EXPECTED_HASH, agv_interfaces__msg__CommLink__get_type_hash(NULL), sizeof(rosidl_type_hash_t)));
    description.referenced_type_descriptions.data[0].fields = agv_interfaces__msg__CommLink__get_type_description(NULL)->type_description.fields;
    assert(0 == memcmp(&builtin_interfaces__msg__Time__EXPECTED_HASH, builtin_interfaces__msg__Time__get_type_hash(NULL), sizeof(rosidl_type_hash_t)));
    description.referenced_type_descriptions.data[1].fields = builtin_interfaces__msg__Time__get_type_description(NULL)->type_description.fields;
    assert(0 == memcmp(&std_msgs__msg__Header__EXPECTED_HASH, std_msgs__msg__Header__get_type_hash(NULL), sizeof(rosidl_type_hash_t)));
    description.referenced_type_descriptions.data[2].fields = std_msgs__msg__Header__get_type_description(NULL)->type_description.fields;
    constructed = true;
  }
  return &description;
}

static char toplevel_type_raw_source[] =
  "# All links of the robot. Topic /agv/comm/health, about 1 Hz, reliable + transient_local.\n"
  "std_msgs/Header header\n"
  "agv_interfaces/CommLink[] links";

static char msg_encoding[] = "msg";

// Define all individual source functions

const rosidl_runtime_c__type_description__TypeSource *
agv_interfaces__msg__CommHealth__get_individual_type_description_source(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static const rosidl_runtime_c__type_description__TypeSource source = {
    {agv_interfaces__msg__CommHealth__TYPE_NAME, 29, 29},
    {msg_encoding, 3, 3},
    {toplevel_type_raw_source, 145, 145},
  };
  return &source;
}

const rosidl_runtime_c__type_description__TypeSource__Sequence *
agv_interfaces__msg__CommHealth__get_type_description_sources(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_runtime_c__type_description__TypeSource sources[4];
  static const rosidl_runtime_c__type_description__TypeSource__Sequence source_sequence = {sources, 4, 4};
  static bool constructed = false;
  if (!constructed) {
    sources[0] = *agv_interfaces__msg__CommHealth__get_individual_type_description_source(NULL),
    sources[1] = *agv_interfaces__msg__CommLink__get_individual_type_description_source(NULL);
    sources[2] = *builtin_interfaces__msg__Time__get_individual_type_description_source(NULL);
    sources[3] = *std_msgs__msg__Header__get_individual_type_description_source(NULL);
    constructed = true;
  }
  return &source_sequence;
}
