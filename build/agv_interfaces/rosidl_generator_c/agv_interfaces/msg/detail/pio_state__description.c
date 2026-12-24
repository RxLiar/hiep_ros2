// generated from rosidl_generator_c/resource/idl__description.c.em
// with input from agv_interfaces:msg/PioState.idl
// generated code does not contain a copyright notice

#include "agv_interfaces/msg/detail/pio_state__functions.h"

ROSIDL_GENERATOR_C_PUBLIC_agv_interfaces
const rosidl_type_hash_t *
agv_interfaces__msg__PioState__get_type_hash(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_type_hash_t hash = {1, {
      0x35, 0x03, 0x3a, 0x5a, 0x2f, 0x56, 0x2d, 0x7a,
      0x30, 0x78, 0xdf, 0xbd, 0x94, 0x1c, 0x02, 0x5d,
      0x02, 0x7a, 0x0c, 0x05, 0x15, 0x4e, 0x6a, 0x02,
      0x9a, 0x3d, 0x73, 0xfc, 0xa2, 0x04, 0x98, 0x06,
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

static char agv_interfaces__msg__PioState__TYPE_NAME[] = "agv_interfaces/msg/PioState";
static char builtin_interfaces__msg__Time__TYPE_NAME[] = "builtin_interfaces/msg/Time";
static char std_msgs__msg__Header__TYPE_NAME[] = "std_msgs/msg/Header";

// Define type names, field names, and default values
static char agv_interfaces__msg__PioState__FIELD_NAME__header[] = "header";
static char agv_interfaces__msg__PioState__FIELD_NAME__station_id[] = "station_id";
static char agv_interfaces__msg__PioState__FIELD_NAME__valid[] = "valid";
static char agv_interfaces__msg__PioState__FIELD_NAME__es_ok[] = "es_ok";
static char agv_interfaces__msg__PioState__FIELD_NAME__ho_avbl[] = "ho_avbl";
static char agv_interfaces__msg__PioState__FIELD_NAME__l_req[] = "l_req";
static char agv_interfaces__msg__PioState__FIELD_NAME__u_req[] = "u_req";
static char agv_interfaces__msg__PioState__FIELD_NAME__ready[] = "ready";
static char agv_interfaces__msg__PioState__FIELD_NAME__tr_req[] = "tr_req";
static char agv_interfaces__msg__PioState__FIELD_NAME__busy[] = "busy";
static char agv_interfaces__msg__PioState__FIELD_NAME__compt[] = "compt";
static char agv_interfaces__msg__PioState__FIELD_NAME__detail[] = "detail";

static rosidl_runtime_c__type_description__Field agv_interfaces__msg__PioState__FIELDS[] = {
  {
    {agv_interfaces__msg__PioState__FIELD_NAME__header, 6, 6},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_NESTED_TYPE,
      0,
      0,
      {std_msgs__msg__Header__TYPE_NAME, 19, 19},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PioState__FIELD_NAME__station_id, 10, 10},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PioState__FIELD_NAME__valid, 5, 5},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_BOOLEAN,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PioState__FIELD_NAME__es_ok, 5, 5},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_BOOLEAN,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PioState__FIELD_NAME__ho_avbl, 7, 7},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_BOOLEAN,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PioState__FIELD_NAME__l_req, 5, 5},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_BOOLEAN,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PioState__FIELD_NAME__u_req, 5, 5},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_BOOLEAN,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PioState__FIELD_NAME__ready, 5, 5},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_BOOLEAN,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PioState__FIELD_NAME__tr_req, 6, 6},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_BOOLEAN,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PioState__FIELD_NAME__busy, 4, 4},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_BOOLEAN,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PioState__FIELD_NAME__compt, 5, 5},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_BOOLEAN,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PioState__FIELD_NAME__detail, 6, 6},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
};

static rosidl_runtime_c__type_description__IndividualTypeDescription agv_interfaces__msg__PioState__REFERENCED_TYPE_DESCRIPTIONS[] = {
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
agv_interfaces__msg__PioState__get_type_description(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static bool constructed = false;
  static const rosidl_runtime_c__type_description__TypeDescription description = {
    {
      {agv_interfaces__msg__PioState__TYPE_NAME, 27, 27},
      {agv_interfaces__msg__PioState__FIELDS, 12, 12},
    },
    {agv_interfaces__msg__PioState__REFERENCED_TYPE_DESCRIPTIONS, 2, 2},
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
  "std_msgs/Header header\n"
  "string station_id\n"
  "bool   valid\n"
  "bool   es_ok\n"
  "bool   ho_avbl\n"
  "bool   l_req\n"
  "bool   u_req\n"
  "bool   ready\n"
  "bool   tr_req\n"
  "bool   busy\n"
  "bool   compt\n"
  "string detail";

static char msg_encoding[] = "msg";

// Define all individual source functions

const rosidl_runtime_c__type_description__TypeSource *
agv_interfaces__msg__PioState__get_individual_type_description_source(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static const rosidl_runtime_c__type_description__TypeSource source = {
    {agv_interfaces__msg__PioState__TYPE_NAME, 27, 27},
    {msg_encoding, 3, 3},
    {toplevel_type_raw_source, 174, 174},
  };
  return &source;
}

const rosidl_runtime_c__type_description__TypeSource__Sequence *
agv_interfaces__msg__PioState__get_type_description_sources(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_runtime_c__type_description__TypeSource sources[3];
  static const rosidl_runtime_c__type_description__TypeSource__Sequence source_sequence = {sources, 3, 3};
  static bool constructed = false;
  if (!constructed) {
    sources[0] = *agv_interfaces__msg__PioState__get_individual_type_description_source(NULL),
    sources[1] = *builtin_interfaces__msg__Time__get_individual_type_description_source(NULL);
    sources[2] = *std_msgs__msg__Header__get_individual_type_description_source(NULL);
    constructed = true;
  }
  return &source_sequence;
}
