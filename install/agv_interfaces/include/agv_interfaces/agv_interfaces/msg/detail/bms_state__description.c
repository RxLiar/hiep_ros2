// generated from rosidl_generator_c/resource/idl__description.c.em
// with input from agv_interfaces:msg/BmsState.idl
// generated code does not contain a copyright notice

#include "agv_interfaces/msg/detail/bms_state__functions.h"

ROSIDL_GENERATOR_C_PUBLIC_agv_interfaces
const rosidl_type_hash_t *
agv_interfaces__msg__BmsState__get_type_hash(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_type_hash_t hash = {1, {
      0x6b, 0x49, 0xdb, 0x00, 0x80, 0x0e, 0x07, 0xff,
      0x1d, 0x71, 0x0d, 0x1c, 0xee, 0x47, 0x59, 0x68,
      0xbb, 0x13, 0x83, 0x62, 0x20, 0x86, 0x30, 0xf8,
      0x5e, 0xea, 0x38, 0xae, 0x9e, 0x9f, 0xed, 0x44,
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

static char agv_interfaces__msg__BmsState__TYPE_NAME[] = "agv_interfaces/msg/BmsState";
static char builtin_interfaces__msg__Time__TYPE_NAME[] = "builtin_interfaces/msg/Time";
static char std_msgs__msg__Header__TYPE_NAME[] = "std_msgs/msg/Header";

// Define type names, field names, and default values
static char agv_interfaces__msg__BmsState__FIELD_NAME__header[] = "header";
static char agv_interfaces__msg__BmsState__FIELD_NAME__online[] = "online";
static char agv_interfaces__msg__BmsState__FIELD_NAME__transport[] = "transport";
static char agv_interfaces__msg__BmsState__FIELD_NAME__detail[] = "detail";
static char agv_interfaces__msg__BmsState__FIELD_NAME__age_s[] = "age_s";
static char agv_interfaces__msg__BmsState__FIELD_NAME__rx_count[] = "rx_count";
static char agv_interfaces__msg__BmsState__FIELD_NAME__tx_count[] = "tx_count";
static char agv_interfaces__msg__BmsState__FIELD_NAME__error_count[] = "error_count";
static char agv_interfaces__msg__BmsState__FIELD_NAME__voltage_v[] = "voltage_v";
static char agv_interfaces__msg__BmsState__FIELD_NAME__current_a[] = "current_a";
static char agv_interfaces__msg__BmsState__FIELD_NAME__temperature_c[] = "temperature_c";
static char agv_interfaces__msg__BmsState__FIELD_NAME__soc_pct[] = "soc_pct";
static char agv_interfaces__msg__BmsState__FIELD_NAME__soh_pct[] = "soh_pct";
static char agv_interfaces__msg__BmsState__FIELD_NAME__remaining_ah[] = "remaining_ah";
static char agv_interfaces__msg__BmsState__FIELD_NAME__remaining_wh[] = "remaining_wh";
static char agv_interfaces__msg__BmsState__FIELD_NAME__time_to_full_min[] = "time_to_full_min";
static char agv_interfaces__msg__BmsState__FIELD_NAME__time_to_empty_min[] = "time_to_empty_min";
static char agv_interfaces__msg__BmsState__FIELD_NAME__cycles[] = "cycles";
static char agv_interfaces__msg__BmsState__FIELD_NAME__charging[] = "charging";
static char agv_interfaces__msg__BmsState__FIELD_NAME__status_bits[] = "status_bits";
static char agv_interfaces__msg__BmsState__FIELD_NAME__part_number[] = "part_number";
static char agv_interfaces__msg__BmsState__FIELD_NAME__cells[] = "cells";
static char agv_interfaces__msg__BmsState__FIELD_NAME__fw_version[] = "fw_version";

static rosidl_runtime_c__type_description__Field agv_interfaces__msg__BmsState__FIELDS[] = {
  {
    {agv_interfaces__msg__BmsState__FIELD_NAME__header, 6, 6},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_NESTED_TYPE,
      0,
      0,
      {std_msgs__msg__Header__TYPE_NAME, 19, 19},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__BmsState__FIELD_NAME__online, 6, 6},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_BOOLEAN,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__BmsState__FIELD_NAME__transport, 9, 9},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__BmsState__FIELD_NAME__detail, 6, 6},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__BmsState__FIELD_NAME__age_s, 5, 5},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_FLOAT,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__BmsState__FIELD_NAME__rx_count, 8, 8},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT32,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__BmsState__FIELD_NAME__tx_count, 8, 8},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT32,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__BmsState__FIELD_NAME__error_count, 11, 11},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT32,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__BmsState__FIELD_NAME__voltage_v, 9, 9},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_FLOAT,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__BmsState__FIELD_NAME__current_a, 9, 9},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_FLOAT,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__BmsState__FIELD_NAME__temperature_c, 13, 13},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_FLOAT,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__BmsState__FIELD_NAME__soc_pct, 7, 7},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_INT16,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__BmsState__FIELD_NAME__soh_pct, 7, 7},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_INT16,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__BmsState__FIELD_NAME__remaining_ah, 12, 12},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_FLOAT,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__BmsState__FIELD_NAME__remaining_wh, 12, 12},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_FLOAT,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__BmsState__FIELD_NAME__time_to_full_min, 16, 16},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_INT32,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__BmsState__FIELD_NAME__time_to_empty_min, 17, 17},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_INT32,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__BmsState__FIELD_NAME__cycles, 6, 6},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_INT32,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__BmsState__FIELD_NAME__charging, 8, 8},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_BOOLEAN,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__BmsState__FIELD_NAME__status_bits, 11, 11},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT16,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__BmsState__FIELD_NAME__part_number, 11, 11},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__BmsState__FIELD_NAME__cells, 5, 5},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_INT16,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__BmsState__FIELD_NAME__fw_version, 10, 10},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_INT16,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
};

static rosidl_runtime_c__type_description__IndividualTypeDescription agv_interfaces__msg__BmsState__REFERENCED_TYPE_DESCRIPTIONS[] = {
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
agv_interfaces__msg__BmsState__get_type_description(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static bool constructed = false;
  static const rosidl_runtime_c__type_description__TypeDescription description = {
    {
      {agv_interfaces__msg__BmsState__TYPE_NAME, 27, 27},
      {agv_interfaces__msg__BmsState__FIELDS, 23, 23},
    },
    {agv_interfaces__msg__BmsState__REFERENCED_TYPE_DESCRIPTIONS, 2, 2},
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
  "# 4.30.0 - s\\xe1\\xbb\\x91 li\\xe1\\xbb\\x87u \\xc4\\x91\\xe1\\xba\\xa7y \\xc4\\x91\\xe1\\xbb\\xa7 c\\xe1\\xbb\\xa7a pin (BMU). S\\xe1\\xbb\\x91 ch\\xc6\\xb0a bi\\xe1\\xba\\xbft: float = NaN, int = -1, chu\\xe1\\xbb\\x97i r\\xe1\\xbb\\x97ng.\n"
  "std_msgs/Header header\n"
  "bool    online              # c\\xc3\\xb3 \\xc4\\x91i\\xe1\\xbb\\x87n \\xc3\\xa1p, d\\xc3\\xb2ng, SOC m\\xe1\\xbb\\x9bi trong rx_timeout_s\n"
  "string  transport           # can | serial | sim\n"
  "string  detail              # l\\xc3\\xbd do khi m\\xe1\\xba\\xa5t li\\xc3\\xaan l\\xe1\\xba\\xa1c (ti\\xe1\\xba\\xbfng Vi\\xe1\\xbb\\x87t, cho k\\xe1\\xbb\\xb9 s\\xc6\\xb0)\n"
  "float32 age_s               # tu\\xe1\\xbb\\x95i s\\xe1\\xbb\\x91 li\\xe1\\xbb\\x87u ch\\xc3\\xadnh, -1 = ch\\xc6\\xb0a c\\xc3\\xb3\n"
  "uint32  rx_count\n"
  "uint32  tx_count\n"
  "uint32  error_count\n"
  "float32 voltage_v\n"
  "float32 current_a           # d\\xc6\\xb0\\xc6\\xa1ng = s\\xe1\\xba\\xa1c, \\xc3\\xa2m = x\\xe1\\xba\\xa3\n"
  "float32 temperature_c\n"
  "int16   soc_pct\n"
  "int16   soh_pct\n"
  "float32 remaining_ah\n"
  "float32 remaining_wh\n"
  "int32   time_to_full_min\n"
  "int32   time_to_empty_min\n"
  "int32   cycles\n"
  "bool    charging\n"
  "# bit 0 qu\\xc3\\xa1 \\xc3\\xa1p, 1 th\\xe1\\xba\\xa5p \\xc3\\xa1p, 2 qu\\xc3\\xa1 d\\xc3\\xb2ng s\\xe1\\xba\\xa1c, 3 qu\\xc3\\xa1 d\\xc3\\xb2ng x\\xe1\\xba\\xa3, 4 n\\xc3\\xb3ng, 5 l\\xe1\\xba\\xa1nh, 6 l\\xe1\\xbb\\x97i BMU, 7 l\\xe1\\xbb\\x97i qu\\xe1\\xba\\xa1t\n"
  "uint16  status_bits\n"
  "string  part_number\n"
  "int16   cells\n"
  "int16   fw_version";

static char msg_encoding[] = "msg";

// Define all individual source functions

const rosidl_runtime_c__type_description__TypeSource *
agv_interfaces__msg__BmsState__get_individual_type_description_source(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static const rosidl_runtime_c__type_description__TypeSource source = {
    {agv_interfaces__msg__BmsState__TYPE_NAME, 27, 27},
    {msg_encoding, 3, 3},
    {toplevel_type_raw_source, 848, 848},
  };
  return &source;
}

const rosidl_runtime_c__type_description__TypeSource__Sequence *
agv_interfaces__msg__BmsState__get_type_description_sources(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_runtime_c__type_description__TypeSource sources[3];
  static const rosidl_runtime_c__type_description__TypeSource__Sequence source_sequence = {sources, 3, 3};
  static bool constructed = false;
  if (!constructed) {
    sources[0] = *agv_interfaces__msg__BmsState__get_individual_type_description_source(NULL),
    sources[1] = *builtin_interfaces__msg__Time__get_individual_type_description_source(NULL);
    sources[2] = *std_msgs__msg__Header__get_individual_type_description_source(NULL);
    constructed = true;
  }
  return &source_sequence;
}
