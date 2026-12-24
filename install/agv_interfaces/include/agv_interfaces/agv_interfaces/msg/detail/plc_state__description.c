// generated from rosidl_generator_c/resource/idl__description.c.em
// with input from agv_interfaces:msg/PlcState.idl
// generated code does not contain a copyright notice

#include "agv_interfaces/msg/detail/plc_state__functions.h"

ROSIDL_GENERATOR_C_PUBLIC_agv_interfaces
const rosidl_type_hash_t *
agv_interfaces__msg__PlcState__get_type_hash(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_type_hash_t hash = {1, {
      0x2c, 0x43, 0x7d, 0x46, 0x01, 0x15, 0x1d, 0xb9,
      0x96, 0x9b, 0x57, 0x3e, 0x6d, 0xcd, 0xe0, 0x9d,
      0x02, 0x53, 0x5c, 0xeb, 0xe4, 0x86, 0xe8, 0x8f,
      0xe9, 0x6d, 0x34, 0xf6, 0x64, 0x45, 0xc9, 0x14,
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

static char agv_interfaces__msg__PlcState__TYPE_NAME[] = "agv_interfaces/msg/PlcState";
static char builtin_interfaces__msg__Time__TYPE_NAME[] = "builtin_interfaces/msg/Time";
static char std_msgs__msg__Header__TYPE_NAME[] = "std_msgs/msg/Header";

// Define type names, field names, and default values
static char agv_interfaces__msg__PlcState__FIELD_NAME__header[] = "header";
static char agv_interfaces__msg__PlcState__FIELD_NAME__online[] = "online";
static char agv_interfaces__msg__PlcState__FIELD_NAME__port[] = "port";
static char agv_interfaces__msg__PlcState__FIELD_NAME__firmware[] = "firmware";
static char agv_interfaces__msg__PlcState__FIELD_NAME__uptime_ms[] = "uptime_ms";
static char agv_interfaces__msg__PlcState__FIELD_NAME__age_s[] = "age_s";
static char agv_interfaces__msg__PlcState__FIELD_NAME__rtt_ms[] = "rtt_ms";
static char agv_interfaces__msg__PlcState__FIELD_NAME__rx_count[] = "rx_count";
static char agv_interfaces__msg__PlcState__FIELD_NAME__tx_count[] = "tx_count";
static char agv_interfaces__msg__PlcState__FIELD_NAME__crc_errors_host[] = "crc_errors_host";
static char agv_interfaces__msg__PlcState__FIELD_NAME__crc_errors_plc[] = "crc_errors_plc";
static char agv_interfaces__msg__PlcState__FIELD_NAME__nack_count[] = "nack_count";
static char agv_interfaces__msg__PlcState__FIELD_NAME__retry_count[] = "retry_count";
static char agv_interfaces__msg__PlcState__FIELD_NAME__dropped_count[] = "dropped_count";
static char agv_interfaces__msg__PlcState__FIELD_NAME__estop[] = "estop";
static char agv_interfaces__msg__PlcState__FIELD_NAME__stop_button[] = "stop_button";
static char agv_interfaces__msg__PlcState__FIELD_NAME__start_button[] = "start_button";
static char agv_interfaces__msg__PlcState__FIELD_NAME__bumper_left[] = "bumper_left";
static char agv_interfaces__msg__PlcState__FIELD_NAME__bumper_right[] = "bumper_right";
static char agv_interfaces__msg__PlcState__FIELD_NAME__charge_contact[] = "charge_contact";
static char agv_interfaces__msg__PlcState__FIELD_NAME__relay_fault[] = "relay_fault";
static char agv_interfaces__msg__PlcState__FIELD_NAME__horn[] = "horn";
static char agv_interfaces__msg__PlcState__FIELD_NAME__sensor_mask[] = "sensor_mask";
static char agv_interfaces__msg__PlcState__FIELD_NAME__cargo_mask[] = "cargo_mask";
static char agv_interfaces__msg__PlcState__FIELD_NAME__running_mask[] = "running_mask";
static char agv_interfaces__msg__PlcState__FIELD_NAME__fault_mask[] = "fault_mask";
static char agv_interfaces__msg__PlcState__FIELD_NAME__conveyor_mode[] = "conveyor_mode";
static char agv_interfaces__msg__PlcState__FIELD_NAME__tower_light_mask[] = "tower_light_mask";
static char agv_interfaces__msg__PlcState__FIELD_NAME__raw_valid[] = "raw_valid";
static char agv_interfaces__msg__PlcState__FIELD_NAME__x_mask[] = "x_mask";
static char agv_interfaces__msg__PlcState__FIELD_NAME__y_mask[] = "y_mask";

static rosidl_runtime_c__type_description__Field agv_interfaces__msg__PlcState__FIELDS[] = {
  {
    {agv_interfaces__msg__PlcState__FIELD_NAME__header, 6, 6},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_NESTED_TYPE,
      0,
      0,
      {std_msgs__msg__Header__TYPE_NAME, 19, 19},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PlcState__FIELD_NAME__online, 6, 6},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_BOOLEAN,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PlcState__FIELD_NAME__port, 4, 4},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PlcState__FIELD_NAME__firmware, 8, 8},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PlcState__FIELD_NAME__uptime_ms, 9, 9},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT32,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PlcState__FIELD_NAME__age_s, 5, 5},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_FLOAT,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PlcState__FIELD_NAME__rtt_ms, 6, 6},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_FLOAT,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PlcState__FIELD_NAME__rx_count, 8, 8},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT32,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PlcState__FIELD_NAME__tx_count, 8, 8},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT32,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PlcState__FIELD_NAME__crc_errors_host, 15, 15},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT32,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PlcState__FIELD_NAME__crc_errors_plc, 14, 14},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT32,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PlcState__FIELD_NAME__nack_count, 10, 10},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT32,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PlcState__FIELD_NAME__retry_count, 11, 11},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT32,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PlcState__FIELD_NAME__dropped_count, 13, 13},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT32,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PlcState__FIELD_NAME__estop, 5, 5},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_BOOLEAN,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PlcState__FIELD_NAME__stop_button, 11, 11},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_BOOLEAN,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PlcState__FIELD_NAME__start_button, 12, 12},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_BOOLEAN,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PlcState__FIELD_NAME__bumper_left, 11, 11},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_BOOLEAN,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PlcState__FIELD_NAME__bumper_right, 12, 12},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_BOOLEAN,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PlcState__FIELD_NAME__charge_contact, 14, 14},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_BOOLEAN,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PlcState__FIELD_NAME__relay_fault, 11, 11},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_BOOLEAN,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PlcState__FIELD_NAME__horn, 4, 4},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_BOOLEAN,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PlcState__FIELD_NAME__sensor_mask, 11, 11},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT8,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PlcState__FIELD_NAME__cargo_mask, 10, 10},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT8,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PlcState__FIELD_NAME__running_mask, 12, 12},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT8,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PlcState__FIELD_NAME__fault_mask, 10, 10},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT8,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PlcState__FIELD_NAME__conveyor_mode, 13, 13},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT8_ARRAY,
      4,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PlcState__FIELD_NAME__tower_light_mask, 16, 16},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT8,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PlcState__FIELD_NAME__raw_valid, 9, 9},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_BOOLEAN,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PlcState__FIELD_NAME__x_mask, 6, 6},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT32,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__msg__PlcState__FIELD_NAME__y_mask, 6, 6},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT32,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
};

static rosidl_runtime_c__type_description__IndividualTypeDescription agv_interfaces__msg__PlcState__REFERENCED_TYPE_DESCRIPTIONS[] = {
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
agv_interfaces__msg__PlcState__get_type_description(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static bool constructed = false;
  static const rosidl_runtime_c__type_description__TypeDescription description = {
    {
      {agv_interfaces__msg__PlcState__TYPE_NAME, 27, 27},
      {agv_interfaces__msg__PlcState__FIELDS, 31, 31},
    },
    {agv_interfaces__msg__PlcState__REFERENCED_TYPE_DESCRIPTIONS, 2, 2},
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
  "# 4.29.0 - tr\\xe1\\xba\\xa1ng th\\xc3\\xa1i \\xc4\\x91\\xe1\\xba\\xa7y \\xc4\\x91\\xe1\\xbb\\xa7 c\\xe1\\xbb\\xa7a PLC IO Mega2560, m\\xe1\\xbb\\x99t ngu\\xe1\\xbb\\x93n duy nh\\xe1\\xba\\xa5t. Ph\\xc3\\xa1t sau m\\xe1\\xbb\\x97i POLL (20 Hz), 5 Hz khi m\\xe1\\xba\\xa5t k\\xe1\\xba\\xbft n\\xe1\\xbb\\x91i.\n"
  "std_msgs/Header header\n"
  "bool    online              # c\\xc3\\xb3 d\\xe1\\xbb\\xaf li\\xe1\\xbb\\x87u trong 1 s g\\xe1\\xba\\xa7n nh\\xe1\\xba\\xa5t\n"
  "string  port\n"
  "string  firmware\n"
  "uint32  uptime_ms\n"
  "float32 age_s               # tu\\xe1\\xbb\\x95i d\\xe1\\xbb\\xaf li\\xe1\\xbb\\x87u, -1 = ch\\xc6\\xb0a c\\xc3\\xb3\n"
  "float32 rtt_ms              # POLL -> ACK, -1 = ch\\xc6\\xb0a c\\xc3\\xb3\n"
  "uint32  rx_count\n"
  "uint32  tx_count\n"
  "uint32  crc_errors_host\n"
  "uint32  crc_errors_plc\n"
  "uint32  nack_count\n"
  "uint32  retry_count\n"
  "uint32  dropped_count       # l\\xe1\\xbb\\x87nh b\\xe1\\xbb\\x8b b\\xe1\\xbb\\x8f v\\xc3\\xac qu\\xc3\\xa1 tu\\xe1\\xbb\\x95i / m\\xe1\\xba\\xa5t c\\xe1\\xbb\\x95ng\n"
  "# \\xc4\\x91\\xe1\\xba\\xa7u v\\xc3\\xa0o \\xc4\\x91\\xc3\\xa3 l\\xe1\\xbb\\x8dc rung v\\xc3\\xa0 hi\\xe1\\xbb\\x83u theo ngh\\xc4\\xa9a v\\xe1\\xba\\xadn h\\xc3\\xa0nh\n"
  "bool    estop\n"
  "bool    stop_button\n"
  "bool    start_button\n"
  "bool    bumper_left\n"
  "bool    bumper_right\n"
  "bool    charge_contact\n"
  "bool    relay_fault         # nh\\xe1\\xba\\xa5n E-stop nh\\xc6\\xb0ng r\\xc6\\xa1-le kh\\xc3\\xb4ng nh\\xe1\\xba\\xa3\n"
  "bool    horn\n"
  "uint8   sensor_mask         # bit 0..7 = c\\xe1\\xba\\xa3m bi\\xe1\\xba\\xbfn 1A 1B 2A 2B 3A 3B 4A 4B\n"
  "uint8   cargo_mask\n"
  "uint8   running_mask\n"
  "uint8   fault_mask\n"
  "uint8[4] conveyor_mode      # 0 ngh\\xe1\\xbb\\x89, 1 nh\\xe1\\xba\\xadn, 2 tr\\xe1\\xba\\xa3, 3 l\\xe1\\xbb\\x97i\n"
  "uint8   tower_light_mask\n"
  "# \\xc4\\x91\\xe1\\xba\\xa7u n\\xe1\\xbb\\x91i tr\\xc3\\xaan bo (firmware >= 0.7.0)\n"
  "bool    raw_valid\n"
  "uint32  x_mask              # bit n = Xn \\xc4\\x91ang c\\xc3\\xb3 t\\xc3\\xadn hi\\xe1\\xbb\\x87u (opto d\\xe1\\xba\\xabn)\n"
  "uint32  y_mask              # bit n = Yn \\xc4\\x91ang b\\xe1\\xba\\xadt";

static char msg_encoding[] = "msg";

// Define all individual source functions

const rosidl_runtime_c__type_description__TypeSource *
agv_interfaces__msg__PlcState__get_individual_type_description_source(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static const rosidl_runtime_c__type_description__TypeSource source = {
    {agv_interfaces__msg__PlcState__TYPE_NAME, 27, 27},
    {msg_encoding, 3, 3},
    {toplevel_type_raw_source, 1185, 1185},
  };
  return &source;
}

const rosidl_runtime_c__type_description__TypeSource__Sequence *
agv_interfaces__msg__PlcState__get_type_description_sources(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_runtime_c__type_description__TypeSource sources[3];
  static const rosidl_runtime_c__type_description__TypeSource__Sequence source_sequence = {sources, 3, 3};
  static bool constructed = false;
  if (!constructed) {
    sources[0] = *agv_interfaces__msg__PlcState__get_individual_type_description_source(NULL),
    sources[1] = *builtin_interfaces__msg__Time__get_individual_type_description_source(NULL);
    sources[2] = *std_msgs__msg__Header__get_individual_type_description_source(NULL);
    constructed = true;
  }
  return &source_sequence;
}
