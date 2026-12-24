// generated from rosidl_typesupport_cpp/resource/idl__type_support.cpp.em
// with input from agv_interfaces:srv/SoftEstop.idl
// generated code does not contain a copyright notice

#include "cstddef"
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "agv_interfaces/srv/detail/soft_estop__functions.h"
#include "agv_interfaces/srv/detail/soft_estop__struct.hpp"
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

typedef struct _SoftEstop_Request_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _SoftEstop_Request_type_support_ids_t;

static const _SoftEstop_Request_type_support_ids_t _SoftEstop_Request_message_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_cpp",  // ::rosidl_typesupport_fastrtps_cpp::typesupport_identifier,
    "rosidl_typesupport_introspection_cpp",  // ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  }
};

typedef struct _SoftEstop_Request_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _SoftEstop_Request_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _SoftEstop_Request_type_support_symbol_names_t _SoftEstop_Request_message_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, agv_interfaces, srv, SoftEstop_Request)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, agv_interfaces, srv, SoftEstop_Request)),
  }
};

typedef struct _SoftEstop_Request_type_support_data_t
{
  void * data[2];
} _SoftEstop_Request_type_support_data_t;

static _SoftEstop_Request_type_support_data_t _SoftEstop_Request_message_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _SoftEstop_Request_message_typesupport_map = {
  2,
  "agv_interfaces",
  &_SoftEstop_Request_message_typesupport_ids.typesupport_identifier[0],
  &_SoftEstop_Request_message_typesupport_symbol_names.symbol_name[0],
  &_SoftEstop_Request_message_typesupport_data.data[0],
};

static const rosidl_message_type_support_t SoftEstop_Request_message_type_support_handle = {
  ::rosidl_typesupport_cpp::typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_SoftEstop_Request_message_typesupport_map),
  ::rosidl_typesupport_cpp::get_message_typesupport_handle_function,
  &agv_interfaces__srv__SoftEstop_Request__get_type_hash,
  &agv_interfaces__srv__SoftEstop_Request__get_type_description,
  &agv_interfaces__srv__SoftEstop_Request__get_type_description_sources,
};

}  // namespace rosidl_typesupport_cpp

}  // namespace srv

}  // namespace agv_interfaces

namespace rosidl_typesupport_cpp
{

template<>
ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<agv_interfaces::srv::SoftEstop_Request>()
{
  return &::agv_interfaces::srv::rosidl_typesupport_cpp::SoftEstop_Request_message_type_support_handle;
}

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_cpp, agv_interfaces, srv, SoftEstop_Request)() {
  return get_message_type_support_handle<agv_interfaces::srv::SoftEstop_Request>();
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
// #include "agv_interfaces/srv/detail/soft_estop__functions.h"
// already included above
// #include "agv_interfaces/srv/detail/soft_estop__struct.hpp"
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

typedef struct _SoftEstop_Response_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _SoftEstop_Response_type_support_ids_t;

static const _SoftEstop_Response_type_support_ids_t _SoftEstop_Response_message_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_cpp",  // ::rosidl_typesupport_fastrtps_cpp::typesupport_identifier,
    "rosidl_typesupport_introspection_cpp",  // ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  }
};

typedef struct _SoftEstop_Response_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _SoftEstop_Response_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _SoftEstop_Response_type_support_symbol_names_t _SoftEstop_Response_message_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, agv_interfaces, srv, SoftEstop_Response)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, agv_interfaces, srv, SoftEstop_Response)),
  }
};

typedef struct _SoftEstop_Response_type_support_data_t
{
  void * data[2];
} _SoftEstop_Response_type_support_data_t;

static _SoftEstop_Response_type_support_data_t _SoftEstop_Response_message_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _SoftEstop_Response_message_typesupport_map = {
  2,
  "agv_interfaces",
  &_SoftEstop_Response_message_typesupport_ids.typesupport_identifier[0],
  &_SoftEstop_Response_message_typesupport_symbol_names.symbol_name[0],
  &_SoftEstop_Response_message_typesupport_data.data[0],
};

static const rosidl_message_type_support_t SoftEstop_Response_message_type_support_handle = {
  ::rosidl_typesupport_cpp::typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_SoftEstop_Response_message_typesupport_map),
  ::rosidl_typesupport_cpp::get_message_typesupport_handle_function,
  &agv_interfaces__srv__SoftEstop_Response__get_type_hash,
  &agv_interfaces__srv__SoftEstop_Response__get_type_description,
  &agv_interfaces__srv__SoftEstop_Response__get_type_description_sources,
};

}  // namespace rosidl_typesupport_cpp

}  // namespace srv

}  // namespace agv_interfaces

namespace rosidl_typesupport_cpp
{

template<>
ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<agv_interfaces::srv::SoftEstop_Response>()
{
  return &::agv_interfaces::srv::rosidl_typesupport_cpp::SoftEstop_Response_message_type_support_handle;
}

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_cpp, agv_interfaces, srv, SoftEstop_Response)() {
  return get_message_type_support_handle<agv_interfaces::srv::SoftEstop_Response>();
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
// #include "agv_interfaces/srv/detail/soft_estop__functions.h"
// already included above
// #include "agv_interfaces/srv/detail/soft_estop__struct.hpp"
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

typedef struct _SoftEstop_Event_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _SoftEstop_Event_type_support_ids_t;

static const _SoftEstop_Event_type_support_ids_t _SoftEstop_Event_message_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_cpp",  // ::rosidl_typesupport_fastrtps_cpp::typesupport_identifier,
    "rosidl_typesupport_introspection_cpp",  // ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  }
};

typedef struct _SoftEstop_Event_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _SoftEstop_Event_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _SoftEstop_Event_type_support_symbol_names_t _SoftEstop_Event_message_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, agv_interfaces, srv, SoftEstop_Event)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, agv_interfaces, srv, SoftEstop_Event)),
  }
};

typedef struct _SoftEstop_Event_type_support_data_t
{
  void * data[2];
} _SoftEstop_Event_type_support_data_t;

static _SoftEstop_Event_type_support_data_t _SoftEstop_Event_message_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _SoftEstop_Event_message_typesupport_map = {
  2,
  "agv_interfaces",
  &_SoftEstop_Event_message_typesupport_ids.typesupport_identifier[0],
  &_SoftEstop_Event_message_typesupport_symbol_names.symbol_name[0],
  &_SoftEstop_Event_message_typesupport_data.data[0],
};

static const rosidl_message_type_support_t SoftEstop_Event_message_type_support_handle = {
  ::rosidl_typesupport_cpp::typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_SoftEstop_Event_message_typesupport_map),
  ::rosidl_typesupport_cpp::get_message_typesupport_handle_function,
  &agv_interfaces__srv__SoftEstop_Event__get_type_hash,
  &agv_interfaces__srv__SoftEstop_Event__get_type_description,
  &agv_interfaces__srv__SoftEstop_Event__get_type_description_sources,
};

}  // namespace rosidl_typesupport_cpp

}  // namespace srv

}  // namespace agv_interfaces

namespace rosidl_typesupport_cpp
{

template<>
ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<agv_interfaces::srv::SoftEstop_Event>()
{
  return &::agv_interfaces::srv::rosidl_typesupport_cpp::SoftEstop_Event_message_type_support_handle;
}

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_cpp, agv_interfaces, srv, SoftEstop_Event)() {
  return get_message_type_support_handle<agv_interfaces::srv::SoftEstop_Event>();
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
// #include "agv_interfaces/srv/detail/soft_estop__struct.hpp"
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

typedef struct _SoftEstop_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _SoftEstop_type_support_ids_t;

static const _SoftEstop_type_support_ids_t _SoftEstop_service_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_cpp",  // ::rosidl_typesupport_fastrtps_cpp::typesupport_identifier,
    "rosidl_typesupport_introspection_cpp",  // ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  }
};

typedef struct _SoftEstop_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _SoftEstop_type_support_symbol_names_t;
#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _SoftEstop_type_support_symbol_names_t _SoftEstop_service_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, agv_interfaces, srv, SoftEstop)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, agv_interfaces, srv, SoftEstop)),
  }
};

typedef struct _SoftEstop_type_support_data_t
{
  void * data[2];
} _SoftEstop_type_support_data_t;

static _SoftEstop_type_support_data_t _SoftEstop_service_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _SoftEstop_service_typesupport_map = {
  2,
  "agv_interfaces",
  &_SoftEstop_service_typesupport_ids.typesupport_identifier[0],
  &_SoftEstop_service_typesupport_symbol_names.symbol_name[0],
  &_SoftEstop_service_typesupport_data.data[0],
};

static const rosidl_service_type_support_t SoftEstop_service_type_support_handle = {
  ::rosidl_typesupport_cpp::typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_SoftEstop_service_typesupport_map),
  ::rosidl_typesupport_cpp::get_service_typesupport_handle_function,
  ::rosidl_typesupport_cpp::get_message_type_support_handle<agv_interfaces::srv::SoftEstop_Request>(),
  ::rosidl_typesupport_cpp::get_message_type_support_handle<agv_interfaces::srv::SoftEstop_Response>(),
  ::rosidl_typesupport_cpp::get_message_type_support_handle<agv_interfaces::srv::SoftEstop_Event>(),
  &::rosidl_typesupport_cpp::service_create_event_message<agv_interfaces::srv::SoftEstop>,
  &::rosidl_typesupport_cpp::service_destroy_event_message<agv_interfaces::srv::SoftEstop>,
  &agv_interfaces__srv__SoftEstop__get_type_hash,
  &agv_interfaces__srv__SoftEstop__get_type_description,
  &agv_interfaces__srv__SoftEstop__get_type_description_sources,
};

}  // namespace rosidl_typesupport_cpp

}  // namespace srv

}  // namespace agv_interfaces

namespace rosidl_typesupport_cpp
{

template<>
ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_service_type_support_t *
get_service_type_support_handle<agv_interfaces::srv::SoftEstop>()
{
  return &::agv_interfaces::srv::rosidl_typesupport_cpp::SoftEstop_service_type_support_handle;
}

}  // namespace rosidl_typesupport_cpp

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_service_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_cpp, agv_interfaces, srv, SoftEstop)() {
  return ::rosidl_typesupport_cpp::get_service_type_support_handle<agv_interfaces::srv::SoftEstop>();
}

#ifdef __cplusplus
}
#endif
