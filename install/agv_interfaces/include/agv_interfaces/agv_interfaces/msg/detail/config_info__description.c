// generated from rosidl_generator_c/resource/idl__description.c.em
// with input from agv_interfaces:msg/ConfigInfo.idl
// generated code does not contain a copyright notice

#include "agv_interfaces/msg/detail/config_info__functions.h"

ROSIDL_GENERATOR_C_PUBLIC_agv_interfaces
const rosidl_type_hash_t *
agv_interfaces__msg__ConfigInfo__get_type_hash(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_type_hash_t hash = {1, {
      0x23, 0xab, 0x7f, 0x43, 0x80, 0x63, 0x57, 0x8a,
      0x1e, 0x42, 0x79, 0xb5, 0x9f, 0xe4, 0xa9, 0x7e,
      0xf0, 0xb8, 0x88, 0x9b, 0xf6, 0x3a, 0x29, 0xc3,
      0xbc, 0xe7, 0xc1, 0x98, 0x7a, 0x8e, 0xc0, 0x41,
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

static char agv_interfaces__msg__ConfigInfo__TYPE_NAME[] = "agv_interfaces/msg/ConfigInfo";
static char builtin_interfaces__msg__Time__TYPE_NAME[] = "builtin_interfaces/msg/Time";

// Define type names, field names, and default values
static char agv_interfaces__msg__ConfigInfo__FIELD_NAME__loaded_at[] = "loaded_at";
static char agv_interfaces__msg__ConfigInfo__FIELD_NAME__schema_version[] = "schema_version";
static char agv_interfaces__msg__ConfigInfo__FIELD_NAME__model[] = "model";
static char agv_interfaces__msg__ConfigInfo__FIELD_NAME__robot_name[] = "robot_name";
static char agv_interfaces__msg__ConfigInfo__FIELD_NAME__config_version[] = "config_version";
static char agv_interfaces__msg__ConfigInfo__FIELD_NAME__config_hash[] = "config_hash";
static char agv_interfaces__msg__ConfigInfo__FIELD_NAME__sources_verified[] = "sources_verified";
static char agv_interfaces__msg__ConfigInfo__FIELD_NAME__warnings[] = "warnings";

static rosidl_runtime_c__type_description__Field agv_interfaces__msg__ConfigInfo__FIELDS[] = {
  {
    {agv_interfaces__msg__ConfigInfo__FIELD_NAME__loaded_at, 9, 9},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_NESTED_TYPE,
      0,
      0,
      {builtin_interfaces__msg__Time__TYPE_NAME, 27, 27},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__ConfigInfo__FIELD_NAME__schema_version, 14, 14},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__ConfigInfo__FIELD_NAME__model, 5, 5},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__ConfigInfo__FIELD_NAME__robot_name, 10, 10},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__ConfigInfo__FIELD_NAME__config_version, 14, 14},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__ConfigInfo__FIELD_NAME__config_hash, 11, 11},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__ConfigInfo__FIELD_NAME__sources_verified, 16, 16},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_BOOLEAN,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__ConfigInfo__FIELD_NAME__warnings, 8, 8},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING_UNBOUNDED_SEQUENCE,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
};

static rosidl_runtime_c__type_description__IndividualTypeDescription agv_interfaces__msg__ConfigInfo__REFERENCED_TYPE_DESCRIPTIONS[] = {
  {
    {builtin_interfaces__msg__Time__TYPE_NAME, 27, 27},
    {NULL, 0, 0},
  },
};

const rosidl_runtime_c__type_description__TypeDescription *
agv_interfaces__msg__ConfigInfo__get_type_description(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static bool constructed = false;
  static const rosidl_runtime_c__type_description__TypeDescription description = {
    {
      {agv_interfaces__msg__ConfigInfo__TYPE_NAME, 29, 29},
      {agv_interfaces__msg__ConfigInfo__FIELDS, 8, 8},
    },
    {agv_interfaces__msg__ConfigInfo__REFERENCED_TYPE_DESCRIPTIONS, 1, 1},
  };
  if (!constructed) {
    assert(0 == memcmp(&builtin_interfaces__msg__Time__EXPECTED_HASH, builtin_interfaces__msg__Time__get_type_hash(NULL), sizeof(rosidl_type_hash_t)));
    description.referenced_type_descriptions.data[0].fields = builtin_interfaces__msg__Time__get_type_description(NULL)->type_description.fields;
    constructed = true;
  }
  return &description;
}

static char toplevel_type_raw_source[] =
  "# Which configuration is this robot running?  Published once by agv_config/config_info_node\n"
  "# (QoS: reliable + transient_local, depth 1) so any node, the gateway and the ACS can read it late.\n"
  "builtin_interfaces/Time loaded_at\n"
  "string schema_version      # layout of agv_config.yaml, e.g. \"1\"\n"
  "string model               # product line, e.g. BUSAN_AMR\n"
  "string robot_name          # e.g. BUSAN_AMR_01\n"
  "string config_version      # semver written in the config, e.g. 0.1.0\n"
  "string config_hash         # sha256 (hex) of the resolved configuration: same hash = same behaviour\n"
  "bool   sources_verified    # false when the files on disk no longer match the generated outputs\n"
  "string[] warnings          # non-fatal findings of the validator";

static char msg_encoding[] = "msg";

// Define all individual source functions

const rosidl_runtime_c__type_description__TypeSource *
agv_interfaces__msg__ConfigInfo__get_individual_type_description_source(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static const rosidl_runtime_c__type_description__TypeSource source = {
    {agv_interfaces__msg__ConfigInfo__TYPE_NAME, 29, 29},
    {msg_encoding, 3, 3},
    {toplevel_type_raw_source, 727, 727},
  };
  return &source;
}

const rosidl_runtime_c__type_description__TypeSource__Sequence *
agv_interfaces__msg__ConfigInfo__get_type_description_sources(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_runtime_c__type_description__TypeSource sources[2];
  static const rosidl_runtime_c__type_description__TypeSource__Sequence source_sequence = {sources, 2, 2};
  static bool constructed = false;
  if (!constructed) {
    sources[0] = *agv_interfaces__msg__ConfigInfo__get_individual_type_description_source(NULL),
    sources[1] = *builtin_interfaces__msg__Time__get_individual_type_description_source(NULL);
    constructed = true;
  }
  return &source_sequence;
}
