// generated from rosidl_generator_c/resource/idl__description.c.em
// with input from agv_interfaces:srv/SetMode.idl
// generated code does not contain a copyright notice

#include "agv_interfaces/srv/detail/set_mode__functions.h"

ROSIDL_GENERATOR_C_PUBLIC_agv_interfaces
const rosidl_type_hash_t *
agv_interfaces__srv__SetMode__get_type_hash(
  const rosidl_service_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_type_hash_t hash = {1, {
      0x3f, 0x06, 0xfc, 0xcb, 0x14, 0xaf, 0xa0, 0x7f,
      0x19, 0xaf, 0x36, 0xd1, 0x48, 0x9c, 0xd0, 0x7f,
      0xa2, 0xda, 0x86, 0x4a, 0x30, 0x53, 0x9a, 0x41,
      0x9f, 0x9b, 0xeb, 0x16, 0x08, 0xf7, 0xaf, 0x17,
    }};
  return &hash;
}

ROSIDL_GENERATOR_C_PUBLIC_agv_interfaces
const rosidl_type_hash_t *
agv_interfaces__srv__SetMode_Request__get_type_hash(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_type_hash_t hash = {1, {
      0x26, 0x33, 0x78, 0x3d, 0x12, 0x75, 0xef, 0x89,
      0x7e, 0xed, 0xa1, 0x2f, 0x57, 0x48, 0xa6, 0x0d,
      0xdd, 0xf4, 0xd4, 0x5e, 0x51, 0xff, 0x87, 0xd8,
      0x63, 0xd1, 0xf2, 0x7d, 0x60, 0x34, 0x3f, 0x2f,
    }};
  return &hash;
}

ROSIDL_GENERATOR_C_PUBLIC_agv_interfaces
const rosidl_type_hash_t *
agv_interfaces__srv__SetMode_Response__get_type_hash(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_type_hash_t hash = {1, {
      0x79, 0xf4, 0x67, 0x3a, 0xa4, 0x1b, 0x81, 0xab,
      0x6c, 0xb2, 0x69, 0x22, 0x78, 0xff, 0x18, 0xd7,
      0x1b, 0x61, 0xee, 0x25, 0x08, 0xe2, 0x2e, 0x54,
      0xe4, 0x0d, 0x63, 0x43, 0xc9, 0x11, 0x48, 0x06,
    }};
  return &hash;
}

ROSIDL_GENERATOR_C_PUBLIC_agv_interfaces
const rosidl_type_hash_t *
agv_interfaces__srv__SetMode_Event__get_type_hash(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_type_hash_t hash = {1, {
      0xbe, 0xeb, 0x8b, 0x4b, 0x66, 0x5a, 0x49, 0xb1,
      0xf8, 0x1a, 0x8d, 0x8c, 0xc9, 0x17, 0xd0, 0x85,
      0x96, 0xa9, 0xe0, 0xf6, 0xec, 0xb3, 0x9d, 0xc9,
      0x70, 0x54, 0x44, 0x51, 0xb0, 0x99, 0x48, 0x1b,
    }};
  return &hash;
}

#include <assert.h>
#include <string.h>

// Include directives for referenced types
#include "service_msgs/msg/detail/service_event_info__functions.h"
#include "builtin_interfaces/msg/detail/time__functions.h"

// Hashes for external referenced types
#ifndef NDEBUG
static const rosidl_type_hash_t builtin_interfaces__msg__Time__EXPECTED_HASH = {1, {
    0xb1, 0x06, 0x23, 0x5e, 0x25, 0xa4, 0xc5, 0xed,
    0x35, 0x09, 0x8a, 0xa0, 0xa6, 0x1a, 0x3e, 0xe9,
    0xc9, 0xb1, 0x8d, 0x19, 0x7f, 0x39, 0x8b, 0x0e,
    0x42, 0x06, 0xce, 0xa9, 0xac, 0xf9, 0xc1, 0x97,
  }};
static const rosidl_type_hash_t service_msgs__msg__ServiceEventInfo__EXPECTED_HASH = {1, {
    0x41, 0xbc, 0xbb, 0xe0, 0x7a, 0x75, 0xc9, 0xb5,
    0x2b, 0xc9, 0x6b, 0xfd, 0x5c, 0x24, 0xd7, 0xf0,
    0xfc, 0x0a, 0x08, 0xc0, 0xcb, 0x79, 0x21, 0xb3,
    0x37, 0x3c, 0x57, 0x32, 0x34, 0x5a, 0x6f, 0x45,
  }};
#endif

static char agv_interfaces__srv__SetMode__TYPE_NAME[] = "agv_interfaces/srv/SetMode";
static char agv_interfaces__srv__SetMode_Event__TYPE_NAME[] = "agv_interfaces/srv/SetMode_Event";
static char agv_interfaces__srv__SetMode_Request__TYPE_NAME[] = "agv_interfaces/srv/SetMode_Request";
static char agv_interfaces__srv__SetMode_Response__TYPE_NAME[] = "agv_interfaces/srv/SetMode_Response";
static char builtin_interfaces__msg__Time__TYPE_NAME[] = "builtin_interfaces/msg/Time";
static char service_msgs__msg__ServiceEventInfo__TYPE_NAME[] = "service_msgs/msg/ServiceEventInfo";

// Define type names, field names, and default values
static char agv_interfaces__srv__SetMode__FIELD_NAME__request_message[] = "request_message";
static char agv_interfaces__srv__SetMode__FIELD_NAME__response_message[] = "response_message";
static char agv_interfaces__srv__SetMode__FIELD_NAME__event_message[] = "event_message";

static rosidl_runtime_c__type_description__Field agv_interfaces__srv__SetMode__FIELDS[] = {
  {
    {agv_interfaces__srv__SetMode__FIELD_NAME__request_message, 15, 15},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_NESTED_TYPE,
      0,
      0,
      {agv_interfaces__srv__SetMode_Request__TYPE_NAME, 34, 34},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__srv__SetMode__FIELD_NAME__response_message, 16, 16},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_NESTED_TYPE,
      0,
      0,
      {agv_interfaces__srv__SetMode_Response__TYPE_NAME, 35, 35},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__srv__SetMode__FIELD_NAME__event_message, 13, 13},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_NESTED_TYPE,
      0,
      0,
      {agv_interfaces__srv__SetMode_Event__TYPE_NAME, 32, 32},
    },
    {NULL, 0, 0},
  },
};

static rosidl_runtime_c__type_description__IndividualTypeDescription agv_interfaces__srv__SetMode__REFERENCED_TYPE_DESCRIPTIONS[] = {
  {
    {agv_interfaces__srv__SetMode_Event__TYPE_NAME, 32, 32},
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__srv__SetMode_Request__TYPE_NAME, 34, 34},
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__srv__SetMode_Response__TYPE_NAME, 35, 35},
    {NULL, 0, 0},
  },
  {
    {builtin_interfaces__msg__Time__TYPE_NAME, 27, 27},
    {NULL, 0, 0},
  },
  {
    {service_msgs__msg__ServiceEventInfo__TYPE_NAME, 33, 33},
    {NULL, 0, 0},
  },
};

const rosidl_runtime_c__type_description__TypeDescription *
agv_interfaces__srv__SetMode__get_type_description(
  const rosidl_service_type_support_t * type_support)
{
  (void)type_support;
  static bool constructed = false;
  static const rosidl_runtime_c__type_description__TypeDescription description = {
    {
      {agv_interfaces__srv__SetMode__TYPE_NAME, 26, 26},
      {agv_interfaces__srv__SetMode__FIELDS, 3, 3},
    },
    {agv_interfaces__srv__SetMode__REFERENCED_TYPE_DESCRIPTIONS, 5, 5},
  };
  if (!constructed) {
    description.referenced_type_descriptions.data[0].fields = agv_interfaces__srv__SetMode_Event__get_type_description(NULL)->type_description.fields;
    description.referenced_type_descriptions.data[1].fields = agv_interfaces__srv__SetMode_Request__get_type_description(NULL)->type_description.fields;
    description.referenced_type_descriptions.data[2].fields = agv_interfaces__srv__SetMode_Response__get_type_description(NULL)->type_description.fields;
    assert(0 == memcmp(&builtin_interfaces__msg__Time__EXPECTED_HASH, builtin_interfaces__msg__Time__get_type_hash(NULL), sizeof(rosidl_type_hash_t)));
    description.referenced_type_descriptions.data[3].fields = builtin_interfaces__msg__Time__get_type_description(NULL)->type_description.fields;
    assert(0 == memcmp(&service_msgs__msg__ServiceEventInfo__EXPECTED_HASH, service_msgs__msg__ServiceEventInfo__get_type_hash(NULL), sizeof(rosidl_type_hash_t)));
    description.referenced_type_descriptions.data[4].fields = service_msgs__msg__ServiceEventInfo__get_type_description(NULL)->type_description.fields;
    constructed = true;
  }
  return &description;
}
// Define type names, field names, and default values
static char agv_interfaces__srv__SetMode_Request__FIELD_NAME__mode[] = "mode";
static char agv_interfaces__srv__SetMode_Request__FIELD_NAME__requested_by[] = "requested_by";

static rosidl_runtime_c__type_description__Field agv_interfaces__srv__SetMode_Request__FIELDS[] = {
  {
    {agv_interfaces__srv__SetMode_Request__FIELD_NAME__mode, 4, 4},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_UINT8,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__srv__SetMode_Request__FIELD_NAME__requested_by, 12, 12},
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
agv_interfaces__srv__SetMode_Request__get_type_description(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static bool constructed = false;
  static const rosidl_runtime_c__type_description__TypeDescription description = {
    {
      {agv_interfaces__srv__SetMode_Request__TYPE_NAME, 34, 34},
      {agv_interfaces__srv__SetMode_Request__FIELDS, 2, 2},
    },
    {NULL, 0, 0},
  };
  if (!constructed) {
    constructed = true;
  }
  return &description;
}
// Define type names, field names, and default values
static char agv_interfaces__srv__SetMode_Response__FIELD_NAME__accepted[] = "accepted";
static char agv_interfaces__srv__SetMode_Response__FIELD_NAME__reason[] = "reason";

static rosidl_runtime_c__type_description__Field agv_interfaces__srv__SetMode_Response__FIELDS[] = {
  {
    {agv_interfaces__srv__SetMode_Response__FIELD_NAME__accepted, 8, 8},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_BOOLEAN,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__srv__SetMode_Response__FIELD_NAME__reason, 6, 6},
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
agv_interfaces__srv__SetMode_Response__get_type_description(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static bool constructed = false;
  static const rosidl_runtime_c__type_description__TypeDescription description = {
    {
      {agv_interfaces__srv__SetMode_Response__TYPE_NAME, 35, 35},
      {agv_interfaces__srv__SetMode_Response__FIELDS, 2, 2},
    },
    {NULL, 0, 0},
  };
  if (!constructed) {
    constructed = true;
  }
  return &description;
}
// Define type names, field names, and default values
static char agv_interfaces__srv__SetMode_Event__FIELD_NAME__info[] = "info";
static char agv_interfaces__srv__SetMode_Event__FIELD_NAME__request[] = "request";
static char agv_interfaces__srv__SetMode_Event__FIELD_NAME__response[] = "response";

static rosidl_runtime_c__type_description__Field agv_interfaces__srv__SetMode_Event__FIELDS[] = {
  {
    {agv_interfaces__srv__SetMode_Event__FIELD_NAME__info, 4, 4},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_NESTED_TYPE,
      0,
      0,
      {service_msgs__msg__ServiceEventInfo__TYPE_NAME, 33, 33},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__srv__SetMode_Event__FIELD_NAME__request, 7, 7},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_NESTED_TYPE_BOUNDED_SEQUENCE,
      1,
      0,
      {agv_interfaces__srv__SetMode_Request__TYPE_NAME, 34, 34},
    },
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__srv__SetMode_Event__FIELD_NAME__response, 8, 8},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_NESTED_TYPE_BOUNDED_SEQUENCE,
      1,
      0,
      {agv_interfaces__srv__SetMode_Response__TYPE_NAME, 35, 35},
    },
    {NULL, 0, 0},
  },
};

static rosidl_runtime_c__type_description__IndividualTypeDescription agv_interfaces__srv__SetMode_Event__REFERENCED_TYPE_DESCRIPTIONS[] = {
  {
    {agv_interfaces__srv__SetMode_Request__TYPE_NAME, 34, 34},
    {NULL, 0, 0},
  },
  {
    {agv_interfaces__srv__SetMode_Response__TYPE_NAME, 35, 35},
    {NULL, 0, 0},
  },
  {
    {builtin_interfaces__msg__Time__TYPE_NAME, 27, 27},
    {NULL, 0, 0},
  },
  {
    {service_msgs__msg__ServiceEventInfo__TYPE_NAME, 33, 33},
    {NULL, 0, 0},
  },
};

const rosidl_runtime_c__type_description__TypeDescription *
agv_interfaces__srv__SetMode_Event__get_type_description(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static bool constructed = false;
  static const rosidl_runtime_c__type_description__TypeDescription description = {
    {
      {agv_interfaces__srv__SetMode_Event__TYPE_NAME, 32, 32},
      {agv_interfaces__srv__SetMode_Event__FIELDS, 3, 3},
    },
    {agv_interfaces__srv__SetMode_Event__REFERENCED_TYPE_DESCRIPTIONS, 4, 4},
  };
  if (!constructed) {
    description.referenced_type_descriptions.data[0].fields = agv_interfaces__srv__SetMode_Request__get_type_description(NULL)->type_description.fields;
    description.referenced_type_descriptions.data[1].fields = agv_interfaces__srv__SetMode_Response__get_type_description(NULL)->type_description.fields;
    assert(0 == memcmp(&builtin_interfaces__msg__Time__EXPECTED_HASH, builtin_interfaces__msg__Time__get_type_hash(NULL), sizeof(rosidl_type_hash_t)));
    description.referenced_type_descriptions.data[2].fields = builtin_interfaces__msg__Time__get_type_description(NULL)->type_description.fields;
    assert(0 == memcmp(&service_msgs__msg__ServiceEventInfo__EXPECTED_HASH, service_msgs__msg__ServiceEventInfo__get_type_hash(NULL), sizeof(rosidl_type_hash_t)));
    description.referenced_type_descriptions.data[3].fields = service_msgs__msg__ServiceEventInfo__get_type_description(NULL)->type_description.fields;
    constructed = true;
  }
  return &description;
}

static char toplevel_type_raw_source[] =
  "# Ask mode_manager to change the mode. The gateway and the HMI only ask; mode_manager decides.\n"
  "uint8  mode                # ModeState.MODE_*\n"
  "string requested_by        # user name or client id, goes to the audit log\n"
  "---\n"
  "bool   accepted\n"
  "string reason              # \"\" when accepted";

static char srv_encoding[] = "srv";
static char implicit_encoding[] = "implicit";

// Define all individual source functions

const rosidl_runtime_c__type_description__TypeSource *
agv_interfaces__srv__SetMode__get_individual_type_description_source(
  const rosidl_service_type_support_t * type_support)
{
  (void)type_support;
  static const rosidl_runtime_c__type_description__TypeSource source = {
    {agv_interfaces__srv__SetMode__TYPE_NAME, 26, 26},
    {srv_encoding, 3, 3},
    {toplevel_type_raw_source, 282, 282},
  };
  return &source;
}

const rosidl_runtime_c__type_description__TypeSource *
agv_interfaces__srv__SetMode_Request__get_individual_type_description_source(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static const rosidl_runtime_c__type_description__TypeSource source = {
    {agv_interfaces__srv__SetMode_Request__TYPE_NAME, 34, 34},
    {implicit_encoding, 8, 8},
    {NULL, 0, 0},
  };
  return &source;
}

const rosidl_runtime_c__type_description__TypeSource *
agv_interfaces__srv__SetMode_Response__get_individual_type_description_source(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static const rosidl_runtime_c__type_description__TypeSource source = {
    {agv_interfaces__srv__SetMode_Response__TYPE_NAME, 35, 35},
    {implicit_encoding, 8, 8},
    {NULL, 0, 0},
  };
  return &source;
}

const rosidl_runtime_c__type_description__TypeSource *
agv_interfaces__srv__SetMode_Event__get_individual_type_description_source(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static const rosidl_runtime_c__type_description__TypeSource source = {
    {agv_interfaces__srv__SetMode_Event__TYPE_NAME, 32, 32},
    {implicit_encoding, 8, 8},
    {NULL, 0, 0},
  };
  return &source;
}

const rosidl_runtime_c__type_description__TypeSource__Sequence *
agv_interfaces__srv__SetMode__get_type_description_sources(
  const rosidl_service_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_runtime_c__type_description__TypeSource sources[6];
  static const rosidl_runtime_c__type_description__TypeSource__Sequence source_sequence = {sources, 6, 6};
  static bool constructed = false;
  if (!constructed) {
    sources[0] = *agv_interfaces__srv__SetMode__get_individual_type_description_source(NULL),
    sources[1] = *agv_interfaces__srv__SetMode_Event__get_individual_type_description_source(NULL);
    sources[2] = *agv_interfaces__srv__SetMode_Request__get_individual_type_description_source(NULL);
    sources[3] = *agv_interfaces__srv__SetMode_Response__get_individual_type_description_source(NULL);
    sources[4] = *builtin_interfaces__msg__Time__get_individual_type_description_source(NULL);
    sources[5] = *service_msgs__msg__ServiceEventInfo__get_individual_type_description_source(NULL);
    constructed = true;
  }
  return &source_sequence;
}

const rosidl_runtime_c__type_description__TypeSource__Sequence *
agv_interfaces__srv__SetMode_Request__get_type_description_sources(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_runtime_c__type_description__TypeSource sources[1];
  static const rosidl_runtime_c__type_description__TypeSource__Sequence source_sequence = {sources, 1, 1};
  static bool constructed = false;
  if (!constructed) {
    sources[0] = *agv_interfaces__srv__SetMode_Request__get_individual_type_description_source(NULL),
    constructed = true;
  }
  return &source_sequence;
}

const rosidl_runtime_c__type_description__TypeSource__Sequence *
agv_interfaces__srv__SetMode_Response__get_type_description_sources(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_runtime_c__type_description__TypeSource sources[1];
  static const rosidl_runtime_c__type_description__TypeSource__Sequence source_sequence = {sources, 1, 1};
  static bool constructed = false;
  if (!constructed) {
    sources[0] = *agv_interfaces__srv__SetMode_Response__get_individual_type_description_source(NULL),
    constructed = true;
  }
  return &source_sequence;
}

const rosidl_runtime_c__type_description__TypeSource__Sequence *
agv_interfaces__srv__SetMode_Event__get_type_description_sources(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_runtime_c__type_description__TypeSource sources[5];
  static const rosidl_runtime_c__type_description__TypeSource__Sequence source_sequence = {sources, 5, 5};
  static bool constructed = false;
  if (!constructed) {
    sources[0] = *agv_interfaces__srv__SetMode_Event__get_individual_type_description_source(NULL),
    sources[1] = *agv_interfaces__srv__SetMode_Request__get_individual_type_description_source(NULL);
    sources[2] = *agv_interfaces__srv__SetMode_Response__get_individual_type_description_source(NULL);
    sources[3] = *builtin_interfaces__msg__Time__get_individual_type_description_source(NULL);
    sources[4] = *service_msgs__msg__ServiceEventInfo__get_individual_type_description_source(NULL);
    constructed = true;
  }
  return &source_sequence;
}
