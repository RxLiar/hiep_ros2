// generated from rosidl_generator_c/resource/idl__description.c.em
// with input from agv_interfaces:msg/ErrorEvent.idl
// generated code does not contain a copyright notice

#include "agv_interfaces/msg/detail/error_event__functions.h"

ROSIDL_GENERATOR_C_PUBLIC_agv_interfaces
const rosidl_type_hash_t *
agv_interfaces__msg__ErrorEvent__get_type_hash(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_type_hash_t hash = {1, {
      0xcb, 0x65, 0x9e, 0x84, 0x28, 0x59, 0x9e, 0x04,
      0x61, 0x89, 0xe4, 0xec, 0x3a, 0x9c, 0x9a, 0xcb,
      0xee, 0x78, 0x96, 0x89, 0xa5, 0x7b, 0xbc, 0x88,
      0x98, 0x0c, 0x89, 0x7b, 0x4d, 0xd8, 0x87, 0x01,
    }};
  return &hash;
}

#include <assert.h>
#include <string.h>

// Include directives for referenced types
#include "builtin_interfaces/msg/detail/time__functions.h"

// Hashes for external referenced types
#ifndef NDEBUG
static const rosidl_type_hash_t builtin_interfaces__msg__Time__EXPECTED_HASH = {1, {
    0xb1, 0x06, 0x23, 0x5e, 0x25, 0xa4, 0xc5, 0xed,
    0x35, 0x09, 0x8a, 0xa0, 0xa6, 0x1a, 0x3e, 0xe9,
    0xc9, 0xb1, 0x8d, 0x19, 0x7f, 0x39, 0x8b, 0x0e,
    0x42, 0x06, 0xce, 0xa9, 0xac, 0xf9, 0xc1, 0x97,
  }};
#endif

static char agv_interfaces__msg__ErrorEvent__TYPE_NAME[] = "agv_interfaces/msg/ErrorEvent";
static char builtin_interfaces__msg__Time__TYPE_NAME[] = "builtin_interfaces/msg/Time";

// Define type names, field names, and default values
static char agv_interfaces__msg__ErrorEvent__FIELD_NAME__stamp[] = "stamp";
static char agv_interfaces__msg__ErrorEvent__FIELD_NAME__code[] = "code";
static char agv_interfaces__msg__ErrorEvent__FIELD_NAME__error_class[] = "error_class";
static char agv_interfaces__msg__ErrorEvent__FIELD_NAME__state[] = "state";
static char agv_interfaces__msg__ErrorEvent__FIELD_NAME__blocks[] = "blocks";
static char agv_interfaces__msg__ErrorEvent__FIELD_NAME__source[] = "source";
static char agv_interfaces__msg__ErrorEvent__FIELD_NAME__detail[] = "detail";
static char agv_interfaces__msg__ErrorEvent__FIELD_NAME__trace_id[] = "trace_id";
static char agv_interfaces__msg__ErrorEvent__FIELD_NAME__config_hash[] = "config_hash";
static char agv_interfaces__msg__ErrorEvent__FIELD_NAME__occurrences[] = "occurrences";

static rosidl_runtime_c__type_description__Field agv_interfaces__msg__ErrorEvent__FIELDS[] = {
  {
    {agv_interfaces__msg__ErrorEvent__FIELD_NAME__stamp, 5, 5},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_NESTED_TYPE,
      0,
      0,
      {builtin_interfaces__msg__Time__TYPE_NAME, 27, 27},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__ErrorEvent__FIELD_NAME__code, 4, 4},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__ErrorEvent__FIELD_NAME__error_class, 11, 11},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT8,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__ErrorEvent__FIELD_NAME__state, 5, 5},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT8,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__ErrorEvent__FIELD_NAME__blocks, 6, 6},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT8,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__ErrorEvent__FIELD_NAME__source, 6, 6},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__ErrorEvent__FIELD_NAME__detail, 6, 6},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__ErrorEvent__FIELD_NAME__trace_id, 8, 8},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__ErrorEvent__FIELD_NAME__config_hash, 11, 11},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__ErrorEvent__FIELD_NAME__occurrences, 11, 11},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT32,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
};

static rosidl_runtime_c__type_description__IndividualTypeDescription agv_interfaces__msg__ErrorEvent__REFERENCED_TYPE_DESCRIPTIONS[] = {
  {
    {builtin_interfaces__msg__Time__TYPE_NAME, 27, 27},
    {NULL, 0, 0},
  },
};

const rosidl_runtime_c__type_description__TypeDescription *
agv_interfaces__msg__ErrorEvent__get_type_description(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static bool constructed = false;
  static const rosidl_runtime_c__type_description__TypeDescription description = {
    {
      {agv_interfaces__msg__ErrorEvent__TYPE_NAME, 29, 29},
      {agv_interfaces__msg__ErrorEvent__FIELDS, 10, 10},
    },
    {agv_interfaces__msg__ErrorEvent__REFERENCED_TYPE_DESCRIPTIONS, 1, 1},
  };
  if (!constructed) {
    assert(0 == memcmp(&builtin_interfaces__msg__Time__EXPECTED_HASH, builtin_interfaces__msg__Time__get_type_hash(NULL), sizeof(rosidl_type_hash_t)));
    description.referenced_type_descriptions.data[0].fields = builtin_interfaces__msg__Time__get_type_description(NULL)->type_description.fields;
    constructed = true;
  }
  return &description;
}

static char toplevel_type_raw_source[] =
  "# One change of one error (raised / cleared / acknowledged). The catalog (error_catalog.yaml) gives\n"
  "# the text, cause and fix for every code; the message only carries the code and the context.\n"
  "uint8 CLASS_WARNING = 0    # keeps running, must be recorded\n"
  "uint8 CLASS_STOP    = 1    # motion stopped; clears itself or needs a reset\n"
  "uint8 CLASS_SAFETY  = 2    # stopped and latched; cleared only by an authorised acknowledgement\n"
  "\n"
  "uint8 STATE_RAISED       = 0\n"
  "uint8 STATE_CLEARED      = 1    # the condition ended and no acknowledgement was needed\n"
  "uint8 STATE_ACKNOWLEDGED = 2    # an operator cleared a latched error\n"
  "uint8 STATE_WAITING_ACK  = 3    # the condition ended but the error stays active until it is acknowledged\n"
  "\n"
  "uint8 BLOCKS_AUTO   = 1         # bit mask of the modes this error forbids (while active)\n"
  "uint8 BLOCKS_MANUAL = 2\n"
  "\n"
  "builtin_interfaces/Time stamp\n"
  "string code                # E001 ...\n"
  "uint8  error_class\n"
  "uint8  state\n"
  "uint8  blocks              # BLOCKS_* bit mask, effective now (an escalated warning blocks more)\n"
  "string source              # node or adapter that detected it\n"
  "string detail              # free text for the log, not translated\n"
  "string trace_id            # mission / order the robot was working on, \"\" if none\n"
  "string config_hash\n"
  "uint32 occurrences         # how many times this code was raised since boot";

static char msg_encoding[] = "msg";

// Define all individual source functions

const rosidl_runtime_c__type_description__TypeSource *
agv_interfaces__msg__ErrorEvent__get_individual_type_description_source(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static const rosidl_runtime_c__type_description__TypeSource source = {
    {agv_interfaces__msg__ErrorEvent__TYPE_NAME, 29, 29},
    {msg_encoding, 3, 3},
    {toplevel_type_raw_source, 1339, 1339},
  };
  return &source;
}

const rosidl_runtime_c__type_description__TypeSource__Sequence *
agv_interfaces__msg__ErrorEvent__get_type_description_sources(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_runtime_c__type_description__TypeSource sources[2];
  static const rosidl_runtime_c__type_description__TypeSource__Sequence source_sequence = {sources, 2, 2};
  static bool constructed = false;
  if (!constructed) {
    sources[0] = *agv_interfaces__msg__ErrorEvent__get_individual_type_description_source(NULL),
    sources[1] = *builtin_interfaces__msg__Time__get_individual_type_description_source(NULL);
    constructed = true;
  }
  return &source_sequence;
}
