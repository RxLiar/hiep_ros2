// generated from rosidl_generator_c/resource/idl__description.c.em
// with input from agv_interfaces:msg/MissionState.idl
// generated code does not contain a copyright notice

#include "agv_interfaces/msg/detail/mission_state__functions.h"

ROSIDL_GENERATOR_C_PUBLIC_agv_interfaces
const rosidl_type_hash_t *
agv_interfaces__msg__MissionState__get_type_hash(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_type_hash_t hash = {1, {
      0x3c, 0xd3, 0xb4, 0x09, 0x53, 0x09, 0xaf, 0x7d,
      0x31, 0xda, 0xb5, 0x37, 0xe3, 0xb2, 0x59, 0x02,
      0xd3, 0xdd, 0x7b, 0xab, 0x62, 0x0c, 0xd0, 0x28,
      0x95, 0x5b, 0x86, 0x3b, 0x76, 0x79, 0x0d, 0x6b,
    }};
  return &hash;
}

#include <assert.h>
#include <string.h>

// Include directives for referenced types
#include "builtin_interfaces/msg/detail/time__functions.h"
#include "std_msgs/msg/detail/header__functions.h"

// Hashes for external referenced types
#ifndef NDEBUG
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

static char agv_interfaces__msg__MissionState__TYPE_NAME[] = "agv_interfaces/msg/MissionState";
static char builtin_interfaces__msg__Time__TYPE_NAME[] = "builtin_interfaces/msg/Time";
static char std_msgs__msg__Header__TYPE_NAME[] = "std_msgs/msg/Header";

// Define type names, field names, and default values
static char agv_interfaces__msg__MissionState__FIELD_NAME__header[] = "header";
static char agv_interfaces__msg__MissionState__FIELD_NAME__order_id[] = "order_id";
static char agv_interfaces__msg__MissionState__FIELD_NAME__order_type[] = "order_type";
static char agv_interfaces__msg__MissionState__FIELD_NAME__source[] = "source";
static char agv_interfaces__msg__MissionState__FIELD_NAME__state[] = "state";
static char agv_interfaces__msg__MissionState__FIELD_NAME__current_step_index[] = "current_step_index";
static char agv_interfaces__msg__MissionState__FIELD_NAME__total_steps[] = "total_steps";
static char agv_interfaces__msg__MissionState__FIELD_NAME__current_station[] = "current_station";
static char agv_interfaces__msg__MissionState__FIELD_NAME__progress_pct[] = "progress_pct";
static char agv_interfaces__msg__MissionState__FIELD_NAME__error_code[] = "error_code";
static char agv_interfaces__msg__MissionState__FIELD_NAME__detail[] = "detail";

static rosidl_runtime_c__type_description__Field agv_interfaces__msg__MissionState__FIELDS[] = {
  {
    {agv_interfaces__msg__MissionState__FIELD_NAME__header, 6, 6},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_NESTED_TYPE,
      0,
      0,
      {std_msgs__msg__Header__TYPE_NAME, 19, 19},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__MissionState__FIELD_NAME__order_id, 8, 8},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__MissionState__FIELD_NAME__order_type, 10, 10},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__MissionState__FIELD_NAME__source, 6, 6},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__MissionState__FIELD_NAME__state, 5, 5},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT8,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__MissionState__FIELD_NAME__current_step_index, 18, 18},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT16,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__MissionState__FIELD_NAME__total_steps, 11, 11},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT16,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__MissionState__FIELD_NAME__current_station, 15, 15},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__MissionState__FIELD_NAME__progress_pct, 12, 12},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_FLOAT,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__MissionState__FIELD_NAME__error_code, 10, 10},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__MissionState__FIELD_NAME__detail, 6, 6},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
};

static rosidl_runtime_c__type_description__IndividualTypeDescription agv_interfaces__msg__MissionState__REFERENCED_TYPE_DESCRIPTIONS[] = {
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
agv_interfaces__msg__MissionState__get_type_description(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static bool constructed = false;
  static const rosidl_runtime_c__type_description__TypeDescription description = {
    {
      {agv_interfaces__msg__MissionState__TYPE_NAME, 31, 31},
      {agv_interfaces__msg__MissionState__FIELDS, 11, 11},
    },
    {agv_interfaces__msg__MissionState__REFERENCED_TYPE_DESCRIPTIONS, 2, 2},
  };
  if (!constructed) {
    assert(0 == memcmp(&builtin_interfaces__msg__Time__EXPECTED_HASH, builtin_interfaces__msg__Time__get_type_hash(NULL), sizeof(rosidl_type_hash_t)));
    description.referenced_type_descriptions.data[0].fields = builtin_interfaces__msg__Time__get_type_description(NULL)->type_description.fields;
    assert(0 == memcmp(&std_msgs__msg__Header__EXPECTED_HASH, std_msgs__msg__Header__get_type_hash(NULL), sizeof(rosidl_type_hash_t)));
    description.referenced_type_descriptions.data[1].fields = std_msgs__msg__Header__get_type_description(NULL)->type_description.fields;
    constructed = true;
  }
  return &description;
}

static char toplevel_type_raw_source[] =
  "uint8 STATE_IDLE             = 0\n"
  "uint8 STATE_EXECUTING        = 1\n"
  "uint8 STATE_PAUSED           = 2\n"
  "uint8 STATE_WAITING_TRANSFER = 3\n"
  "uint8 STATE_CHARGING         = 4\n"
  "uint8 STATE_COMPLETED        = 5\n"
  "uint8 STATE_FAILED           = 6\n"
  "uint8 STATE_CANCELLED        = 7\n"
  "uint8 STATE_WAITING_CONFIRM  = 8\n"
  "\n"
  "std_msgs/Header header\n"
  "string order_id\n"
  "string order_type\n"
  "string source\n"
  "uint8  state\n"
  "uint16 current_step_index\n"
  "uint16 total_steps\n"
  "string current_station\n"
  "float32 progress_pct\n"
  "string error_code\n"
  "string detail";

static char msg_encoding[] = "msg";

// Define all individual source functions

const rosidl_runtime_c__type_description__TypeSource *
agv_interfaces__msg__MissionState__get_individual_type_description_source(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static const rosidl_runtime_c__type_description__TypeSource source = {
    {agv_interfaces__msg__MissionState__TYPE_NAME, 31, 31},
    {msg_encoding, 3, 3},
    {toplevel_type_raw_source, 503, 503},
  };
  return &source;
}

const rosidl_runtime_c__type_description__TypeSource__Sequence *
agv_interfaces__msg__MissionState__get_type_description_sources(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_runtime_c__type_description__TypeSource sources[3];
  static const rosidl_runtime_c__type_description__TypeSource__Sequence source_sequence = {sources, 3, 3};
  static bool constructed = false;
  if (!constructed) {
    sources[0] = *agv_interfaces__msg__MissionState__get_individual_type_description_source(NULL),
    sources[1] = *builtin_interfaces__msg__Time__get_individual_type_description_source(NULL);
    sources[2] = *std_msgs__msg__Header__get_individual_type_description_source(NULL);
    constructed = true;
  }
  return &source_sequence;
}
