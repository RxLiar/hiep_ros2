// generated from rosidl_typesupport_cpp/resource/idl__type_support.cpp.em
// with input from agv_interfaces:srv/SetAuthority.idl
// generated code does not contain a copyright notice

#include "cstddef"
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "agv_interfaces/srv/detail/set_authority__functions.h"
#include "agv_interfaces/srv/detail/set_authority__struct.hpp"
#include "rosidl_typesupport_cpp/identifier.hpp"
#include "rosidl_typesupport_cpp/message_type_support.hpp"
#include "rosidl_typesupport_c/type_support_map.h"
#include "rosidl_typesupport_cpp/message_type_support_dispatch.hpp"
#include "rosidl_typesupport_cpp/visibility_control.h"
#include "rosidl_typesupport_interface/macros.h"

namespace agv_interfaces
{

namespace srv
{

namespace rosidl_typesupport_cpp
{

typedef struct _SetAuthority_Request_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _SetAuthority_Request_type_support_ids_t;

static const _SetAuthority_Request_type_support_ids_t _SetAuthority_Request_message_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_cpp",  // ::rosidl_typesupport_fastrtps_cpp::typesupport_identifier,
    "rosidl_typesupport_introspection_cpp",  // ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  }
};

typedef struct _SetAuthority_Request_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _SetAuthority_Request_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _SetAuthority_Request_type_support_symbol_names_t _SetAuthority_Request_message_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, agv_interfaces, srv, SetAuthority_Request)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, agv_interfaces, srv, SetAuthority_Request)),
  }
};

typedef struct _SetAuthority_Request_type_support_data_t
{
  void * data[2];
} _SetAuthority_Request_type_support_data_t;

static _SetAuthority_Request_type_support_data_t _SetAuthority_Request_message_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _SetAuthority_Request_message_typesupport_map = {
  2,
  "agv_interfaces",
  &_SetAuthority_Request_message_typesupport_ids.typesupport_identifier[0],
  &_SetAuthority_Request_message_typesupport_symbol_names.symbol_name[0],
  &_SetAuthority_Request_message_typesupport_data.data[0],
};

static const rosidl_message_type_support_t SetAuthority_Request_message_type_support_handle = {
  ::rosidl_typesupport_cpp::typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_SetAuthority_Request_message_typesupport_map),
  ::rosidl_typesupport_cpp::get_message_typesupport_handle_function,
  &agv_interfaces__srv__SetAuthority_Request__get_type_hash,
  &agv_interfaces__srv__SetAuthority_Request__get_type_description,
  &agv_interfaces__srv__SetAuthority_Request__get_type_description_sources,
};

}  // namespace rosidl_typesupport_cpp

}  // namespace srv

}  // namespace agv_interfaces

namespace rosidl_typesupport_cpp
{

template<>
ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<agv_interfaces::srv::SetAuthority_Request>()
{
  return &::agv_interfaces::srv::rosidl_typesupport_cpp::SetAuthority_Request_message_type_support_handle;
}

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_cpp, agv_interfaces, srv, SetAuthority_Request)() {
  return get_message_type_support_handle<agv_interfaces::srv::SetAuthority_Request>();
}

#ifdef __cplusplus
}
#endif
}  // namespace rosidl_typesupport_cpp

// already included above
// #include "cstddef"
// already included above
// #include "rosidl_runtime_c/message_type_support_struct.h"
// already included above
// #include "agv_interfaces/srv/detail/set_authority__functions.h"
// already included above
// #include "agv_interfaces/srv/detail/set_authority__struct.hpp"
// already included above
// #include "rosidl_typesupport_cpp/identifier.hpp"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support.hpp"
// already included above
// #include "rosidl_typesupport_c/type_support_map.h"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support_dispatch.hpp"
// already included above
// #include "rosidl_typesupport_cpp/visibility_control.h"
// already included above
// #include "rosidl_typesupport_interface/macros.h"

namespace agv_interfaces
{

namespace srv
{

namespace rosidl_typesupport_cpp
{

typedef struct _SetAuthority_Response_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _SetAuthority_Response_type_support_ids_t;

static const _SetAuthority_Response_type_support_ids_t _SetAuthority_Response_message_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_cpp",  // ::rosidl_typesupport_fastrtps_cpp::typesupport_identifier,
    "rosidl_typesupport_introspection_cpp",  // ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  }
};

typedef struct _SetAuthority_Response_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _SetAuthority_Response_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _SetAuthority_Response_type_support_symbol_names_t _SetAuthority_Response_message_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, agv_interfaces, srv, SetAuthority_Response)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, agv_interfaces, srv, SetAuthority_Response)),
  }
};

typedef struct _SetAuthority_Response_type_support_data_t
{
  void * data[2];
} _SetAuthority_Response_type_support_data_t;

static _SetAuthority_Response_type_support_data_t _SetAuthority_Response_message_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _SetAuthority_Response_message_typesupport_map = {
  2,
  "agv_interfaces",
  &_SetAuthority_Response_message_typesupport_ids.typesupport_identifier[0],
  &_SetAuthority_Response_message_typesupport_symbol_names.symbol_name[0],
  &_SetAuthority_Response_message_typesupport_data.data[0],
};

static const rosidl_message_type_support_t SetAuthority_Response_message_type_support_handle = {
  ::rosidl_typesupport_cpp::typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_SetAuthority_Response_message_typesupport_map),
  ::rosidl_typesupport_cpp::get_message_typesupport_handle_function,
  &agv_interfaces__srv__SetAuthority_Response__get_type_hash,
  &agv_interfaces__srv__SetAuthority_Response__get_type_description,
  &agv_interfaces__srv__SetAuthority_Response__get_type_description_sources,
};

}  // namespace rosidl_typesupport_cpp

}  // namespace srv

}  // namespace agv_interfaces

namespace rosidl_typesupport_cpp
{

template<>
ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<agv_interfaces::srv::SetAuthority_Response>()
{
  return &::agv_interfaces::srv::rosidl_typesupport_cpp::SetAuthority_Response_message_type_support_handle;
}

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_cpp, agv_interfaces, srv, SetAuthority_Response)() {
  return get_message_type_support_handle<agv_interfaces::srv::SetAuthority_Response>();
}

#ifdef __cplusplus
}
#endif
}  // namespace rosidl_typesupport_cpp

// already included above
// #include "cstddef"
// already included above
// #include "rosidl_runtime_c/message_type_support_struct.h"
// already included above
// #include "agv_interfaces/srv/detail/set_authority__functions.h"
// already included above
// #include "agv_interfaces/srv/detail/set_authority__struct.hpp"
// already included above
// #include "rosidl_typesupport_cpp/identifier.hpp"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support.hpp"
// already included above
// #include "rosidl_typesupport_c/type_support_map.h"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support_dispatch.hpp"
// already included above
// #include "rosidl_typesupport_cpp/visibility_control.h"
// already included above
// #include "rosidl_typesupport_interface/macros.h"

namespace agv_interfaces
{

namespace srv
{

namespace rosidl_typesupport_cpp
{

typedef struct _SetAuthority_Event_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _SetAuthority_Event_type_support_ids_t;

static const _SetAuthority_Event_type_support_ids_t _SetAuthority_Event_message_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_cpp",  // ::rosidl_typesupport_fastrtps_cpp::typesupport_identifier,
    "rosidl_typesupport_introspection_cpp",  // ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  }
};

typedef struct _SetAuthority_Event_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _SetAuthority_Event_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _SetAuthority_Event_type_support_symbol_names_t _SetAuthority_Event_message_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, agv_interfaces, srv, SetAuthority_Event)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, agv_interfaces, srv, SetAuthority_Event)),
  }
};

typedef struct _SetAuthority_Event_type_support_data_t
{
  void * data[2];
} _SetAuthority_Event_type_support_data_t;

static _SetAuthority_Event_type_support_data_t _SetAuthority_Event_message_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _SetAuthority_Event_message_typesupport_map = {
  2,
  "agv_interfaces",
  &_SetAuthority_Event_message_typesupport_ids.typesupport_identifier[0],
  &_SetAuthority_Event_message_typesupport_symbol_names.symbol_name[0],
  &_SetAuthority_Event_message_typesupport_data.data[0],
};

static const rosidl_message_type_support_t SetAuthority_Event_message_type_support_handle = {
  ::rosidl_typesupport_cpp::typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_SetAuthority_Event_message_typesupport_map),
  ::rosidl_typesupport_cpp::get_message_typesupport_handle_function,
  &agv_interfaces__srv__SetAuthority_Event__get_type_hash,
  &agv_interfaces__srv__SetAuthority_Event__get_type_description,
  &agv_interfaces__srv__SetAuthority_Event__get_type_description_sources,
};

}  // namespace rosidl_typesupport_cpp

}  // namespace srv

}  // namespace agv_interfaces

namespace rosidl_typesupport_cpp
{

template<>
ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<agv_interfaces::srv::SetAuthority_Event>()
{
  return &::agv_interfaces::srv::rosidl_typesupport_cpp::SetAuthority_Event_message_type_support_handle;
}

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_cpp, agv_interfaces, srv, SetAuthority_Event)() {
  return get_message_type_support_handle<agv_interfaces::srv::SetAuthority_Event>();
}

#ifdef __cplusplus
}
#endif
}  // namespace rosidl_typesupport_cpp

// already included above
// #include "cstddef"
#include "rosidl_runtime_c/service_type_support_struct.h"
#include "rosidl_typesupport_cpp/service_type_support.hpp"
// already included above
// #include "agv_interfaces/srv/detail/set_authority__struct.hpp"
// already included above
// #include "rosidl_typesupport_cpp/identifier.hpp"
// already included above
// #include "rosidl_typesupport_c/type_support_map.h"
#include "rosidl_typesupport_cpp/service_type_support_dispatch.hpp"
// already included above
// #include "rosidl_typesupport_cpp/visibility_control.h"
// already included above
// #include "rosidl_typesupport_interface/macros.h"

namespace agv_interfaces
{

namespace srv
{

namespace rosidl_typesupport_cpp
{

typedef struct _SetAuthority_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _SetAuthority_type_support_ids_t;

static const _SetAuthority_type_support_ids_t _SetAuthority_service_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_cpp",  // ::rosidl_typesupport_fastrtps_cpp::typesupport_identifier,
    "rosidl_typesupport_introspection_cpp",  // ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  }
};

typedef struct _SetAuthority_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _SetAuthority_type_support_symbol_names_t;
#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _SetAuthority_type_support_symbol_names_t _SetAuthority_service_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, agv_interfaces, srv, SetAuthority)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, agv_interfaces, srv, SetAuthority)),
  }
};

typedef struct _SetAuthority_type_support_data_t
{
  void * data[2];
} _SetAuthority_type_support_data_t;

static _SetAuthority_type_support_data_t _SetAuthority_service_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _SetAuthority_service_typesupport_map = {
  2,
  "agv_interfaces",
  &_SetAuthority_service_typesupport_ids.typesupport_identifier[0],
  &_SetAuthority_service_typesupport_symbol_names.symbol_name[0],
  &_SetAuthority_service_typesupport_data.data[0],
};

static const rosidl_service_type_support_t SetAuthority_service_type_support_handle = {
  ::rosidl_typesupport_cpp::typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_SetAuthority_service_typesupport_map),
  ::rosidl_typesupport_cpp::get_service_typesupport_handle_function,
  ::rosidl_typesupport_cpp::get_message_type_support_handle<agv_interfaces::srv::SetAuthority_Request>(),
  ::rosidl_typesupport_cpp::get_message_type_support_handle<agv_interfaces::srv::SetAuthority_Response>(),
  ::rosidl_typesupport_cpp::get_message_type_support_handle<agv_interfaces::srv::SetAuthority_Event>(),
  &::rosidl_typesupport_cpp::service_create_event_message<agv_interfaces::srv::SetAuthority>,
  &::rosidl_typesupport_cpp::service_destroy_event_message<agv_interfaces::srv::SetAuthority>,
  &agv_interfaces__srv__SetAuthority__get_type_hash,
  &agv_interfaces__srv__SetAuthority__get_type_description,
  &agv_interfaces__srv__SetAuthority__get_type_description_sources,
};

}  // namespace rosidl_typesupport_cpp

}  // namespace srv

}  // namespace agv_interfaces

namespace rosidl_typesupport_cpp
{

template<>
ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_service_type_support_t *
get_service_type_support_handle<agv_interfaces::srv::SetAuthority>()
{
  return &::agv_interfaces::srv::rosidl_typesupport_cpp::SetAuthority_service_type_support_handle;
}

}  // namespace rosidl_typesupport_cpp

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_service_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_cpp, agv_interfaces, srv, SetAuthority)() {
  return ::rosidl_typesupport_cpp::get_service_type_support_handle<agv_interfaces::srv::SetAuthority>();
}

#ifdef __cplusplus
}
#endif
