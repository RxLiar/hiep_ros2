// generated from rosidl_generator_c/resource/idl__description.c.em
// with input from agv_interfaces:msg/CommLink.idl
// generated code does not contain a copyright notice

#include "agv_interfaces/msg/detail/comm_link__functions.h"

ROSIDL_GENERATOR_C_PUBLIC_agv_interfaces
const rosidl_type_hash_t *
agv_interfaces__msg__CommLink__get_type_hash(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_type_hash_t hash = {1, {
      0x5a, 0x1a, 0x08, 0x4c, 0x2d, 0xc6, 0x52, 0x08,
      0x84, 0xad, 0x38, 0x28, 0xec, 0xf7, 0x43, 0xfe,
      0xa7, 0xe1, 0x65, 0x55, 0x94, 0x19, 0xf3, 0x41,
      0x8e, 0x51, 0x6f, 0xdd, 0x41, 0xc0, 0x44, 0x1a,
    }};
  return &hash;
}

#include <assert.h>
#include <string.h>

// Include directives for referenced types

// Hashes for external referenced types
#ifndef NDEBUG
#endif

static char agv_interfaces__msg__CommLink__TYPE_NAME[] = "agv_interfaces/msg/CommLink";

// Define type names, field names, and default values
static char agv_interfaces__msg__CommLink__FIELD_NAME__name[] = "name";
static char agv_interfaces__msg__CommLink__FIELD_NAME__protocol[] = "protocol";
static char agv_interfaces__msg__CommLink__FIELD_NAME__state[] = "state";
static char agv_interfaces__msg__CommLink__FIELD_NAME__last_rx_age_s[] = "last_rx_age_s";
static char agv_interfaces__msg__CommLink__FIELD_NAME__rx_count[] = "rx_count";
static char agv_interfaces__msg__CommLink__FIELD_NAME__tx_count[] = "tx_count";
static char agv_interfaces__msg__CommLink__FIELD_NAME__error_count[] = "error_count";
static char agv_interfaces__msg__CommLink__FIELD_NAME__latency_ms[] = "latency_ms";
static char agv_interfaces__msg__CommLink__FIELD_NAME__last_error_code[] = "last_error_code";
static char agv_interfaces__msg__CommLink__FIELD_NAME__detail[] = "detail";

static rosidl_runtime_c__type_description__Field agv_interfaces__msg__CommLink__FIELDS[] = {
  {
    {agv_interfaces__msg__CommLink__FIELD_NAME__name, 4, 4},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__CommLink__FIELD_NAME__protocol, 8, 8},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__CommLink__FIELD_NAME__state, 5, 5},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT8,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__CommLink__FIELD_NAME__last_rx_age_s, 13, 13},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_FLOAT,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__CommLink__FIELD_NAME__rx_count, 8, 8},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT64,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__CommLink__FIELD_NAME__tx_count, 8, 8},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT64,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__CommLink__FIELD_NAME__error_count, 11, 11},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT64,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__CommLink__FIELD_NAME__latency_ms, 10, 10},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_FLOAT,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__CommLink__FIELD_NAME__last_error_code, 15, 15},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__CommLink__FIELD_NAME__detail, 6, 6},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
};

const rosidl_runtime_c__type_description__TypeDescription *
agv_interfaces__msg__CommLink__get_type_description(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static bool constructed = false;
  static const rosidl_runtime_c__type_description__TypeDescription description = {
    {
      {agv_interfaces__msg__CommLink__TYPE_NAME, 27, 27},
      {agv_interfaces__msg__CommLink__FIELDS, 10, 10},
    },
    {NULL, 0, 0},
  };
  if (!constructed) {
    constructed = true;
  }
  return &description;
}

static char toplevel_type_raw_source[] =
  "# Health of ONE communication link (one CAN bus, one OPC UA station, the MQTT broker, the gateway ...).\n"
  "uint8 STATE_UNKNOWN      = 0\n"
  "uint8 STATE_CONNECTED    = 1\n"
  "uint8 STATE_DEGRADED     = 2\n"
  "uint8 STATE_DISCONNECTED = 3\n"
  "\n"
  "string name                # can0, mqtt, opcua:ST_A, gateway\n"
  "string protocol            # can | mqtt | opcua | http\n"
  "uint8  state\n"
  "float32 last_rx_age_s      # seconds since the last frame / message / heartbeat received; -1 = never\n"
  "uint64 rx_count\n"
  "uint64 tx_count\n"
  "uint64 error_count\n"
  "float32 latency_ms         # round trip where it can be measured, -1 otherwise\n"
  "string last_error_code     # E0xx of the last error of this link, \"\" if none\n"
  "string detail";

static char msg_encoding[] = "msg";

// Define all individual source functions

const rosidl_runtime_c__type_description__TypeSource *
agv_interfaces__msg__CommLink__get_individual_type_description_source(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static const rosidl_runtime_c__type_description__TypeSource source = {
    {agv_interfaces__msg__CommLink__TYPE_NAME, 27, 27},
    {msg_encoding, 3, 3},
    {toplevel_type_raw_source, 672, 672},
  };
  return &source;
}

const rosidl_runtime_c__type_description__TypeSource__Sequence *
agv_interfaces__msg__CommLink__get_type_description_sources(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_runtime_c__type_description__TypeSource sources[1];
  static const rosidl_runtime_c__type_description__TypeSource__Sequence source_sequence = {sources, 1, 1};
  static bool constructed = false;
  if (!constructed) {
    sources[0] = *agv_interfaces__msg__CommLink__get_individual_type_description_source(NULL),
    constructed = true;
  }
  return &source_sequence;
}
