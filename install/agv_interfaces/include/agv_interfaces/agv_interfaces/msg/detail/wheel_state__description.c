// generated from rosidl_generator_c/resource/idl__description.c.em
// with input from agv_interfaces:msg/WheelState.idl
// generated code does not contain a copyright notice

#include "agv_interfaces/msg/detail/wheel_state__functions.h"

ROSIDL_GENERATOR_C_PUBLIC_agv_interfaces
const rosidl_type_hash_t *
agv_interfaces__msg__WheelState__get_type_hash(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_type_hash_t hash = {1, {
      0x9b, 0x74, 0xd6, 0x87, 0x8f, 0xb9, 0xda, 0xc9,
      0xb5, 0x88, 0xd7, 0x44, 0x58, 0x82, 0xc4, 0xf6,
      0x63, 0x32, 0x4f, 0xf1, 0xa8, 0x90, 0x63, 0x1f,
      0xa7, 0x08, 0xac, 0x92, 0xbf, 0xb6, 0xb1, 0x9b,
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

static char agv_interfaces__msg__WheelState__TYPE_NAME[] = "agv_interfaces/msg/WheelState";
static char builtin_interfaces__msg__Time__TYPE_NAME[] = "builtin_interfaces/msg/Time";
static char std_msgs__msg__Header__TYPE_NAME[] = "std_msgs/msg/Header";

// Define type names, field names, and default values
static char agv_interfaces__msg__WheelState__FIELD_NAME__header[] = "header";
static char agv_interfaces__msg__WheelState__FIELD_NAME__left_position_rad[] = "left_position_rad";
static char agv_interfaces__msg__WheelState__FIELD_NAME__right_position_rad[] = "right_position_rad";
static char agv_interfaces__msg__WheelState__FIELD_NAME__left_velocity_rad_s[] = "left_velocity_rad_s";
static char agv_interfaces__msg__WheelState__FIELD_NAME__right_velocity_rad_s[] = "right_velocity_rad_s";
static char agv_interfaces__msg__WheelState__FIELD_NAME__left_current_a[] = "left_current_a";
static char agv_interfaces__msg__WheelState__FIELD_NAME__right_current_a[] = "right_current_a";
static char agv_interfaces__msg__WheelState__FIELD_NAME__left_temperature_c[] = "left_temperature_c";
static char agv_interfaces__msg__WheelState__FIELD_NAME__right_temperature_c[] = "right_temperature_c";
static char agv_interfaces__msg__WheelState__FIELD_NAME__left_fault_code[] = "left_fault_code";
static char agv_interfaces__msg__WheelState__FIELD_NAME__right_fault_code[] = "right_fault_code";
static char agv_interfaces__msg__WheelState__FIELD_NAME__enabled[] = "enabled";

static rosidl_runtime_c__type_description__Field agv_interfaces__msg__WheelState__FIELDS[] = {
  {
    {agv_interfaces__msg__WheelState__FIELD_NAME__header, 6, 6},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_NESTED_TYPE,
      0,
      0,
      {std_msgs__msg__Header__TYPE_NAME, 19, 19},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__WheelState__FIELD_NAME__left_position_rad, 17, 17},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_DOUBLE,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__WheelState__FIELD_NAME__right_position_rad, 18, 18},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_DOUBLE,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__WheelState__FIELD_NAME__left_velocity_rad_s, 19, 19},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_DOUBLE,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__WheelState__FIELD_NAME__right_velocity_rad_s, 20, 20},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_DOUBLE,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__WheelState__FIELD_NAME__left_current_a, 14, 14},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_FLOAT,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__WheelState__FIELD_NAME__right_current_a, 15, 15},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_FLOAT,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__WheelState__FIELD_NAME__left_temperature_c, 18, 18},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_FLOAT,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__WheelState__FIELD_NAME__right_temperature_c, 19, 19},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_FLOAT,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__WheelState__FIELD_NAME__left_fault_code, 15, 15},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT16,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__WheelState__FIELD_NAME__right_fault_code, 16, 16},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT16,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__WheelState__FIELD_NAME__enabled, 7, 7},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_BOOLEAN,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
};

static rosidl_runtime_c__type_description__IndividualTypeDescription agv_interfaces__msg__WheelState__REFERENCED_TYPE_DESCRIPTIONS[] = {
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
agv_interfaces__msg__WheelState__get_type_description(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static bool constructed = false;
  static const rosidl_runtime_c__type_description__TypeDescription description = {
    {
      {agv_interfaces__msg__WheelState__TYPE_NAME, 29, 29},
      {agv_interfaces__msg__WheelState__FIELDS, 12, 12},
    },
    {agv_interfaces__msg__WheelState__REFERENCED_TYPE_DESCRIPTIONS, 2, 2},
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
  "# Feedback of both drive wheels from the motor adapter.\n"
  "std_msgs/Header header\n"
  "float64 left_position_rad\n"
  "float64 right_position_rad\n"
  "float64 left_velocity_rad_s\n"
  "float64 right_velocity_rad_s\n"
  "float32 left_current_a\n"
  "float32 right_current_a\n"
  "float32 left_temperature_c\n"
  "float32 right_temperature_c\n"
  "uint16  left_fault_code    # raw driver fault word, 0 = none\n"
  "uint16  right_fault_code\n"
  "bool    enabled";

static char msg_encoding[] = "msg";

// Define all individual source functions

const rosidl_runtime_c__type_description__TypeSource *
agv_interfaces__msg__WheelState__get_individual_type_description_source(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static const rosidl_runtime_c__type_description__TypeSource source = {
    {agv_interfaces__msg__WheelState__TYPE_NAME, 29, 29},
    {msg_encoding, 3, 3},
    {toplevel_type_raw_source, 393, 393},
  };
  return &source;
}

const rosidl_runtime_c__type_description__TypeSource__Sequence *
agv_interfaces__msg__WheelState__get_type_description_sources(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_runtime_c__type_description__TypeSource sources[3];
  static const rosidl_runtime_c__type_description__TypeSource__Sequence source_sequence = {sources, 3, 3};
  static bool constructed = false;
  if (!constructed) {
    sources[0] = *agv_interfaces__msg__WheelState__get_individual_type_description_source(NULL),
    sources[1] = *builtin_interfaces__msg__Time__get_individual_type_description_source(NULL);
    sources[2] = *std_msgs__msg__Header__get_individual_type_description_source(NULL);
    constructed = true;
  }
  return &source_sequence;
}
