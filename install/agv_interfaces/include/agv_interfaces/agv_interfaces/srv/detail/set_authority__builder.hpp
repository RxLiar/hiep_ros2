// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from agv_interfaces:srv/SetAuthority.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/srv/set_authority.hpp"


#ifndef AGV_INTERFACES__SRV__DETAIL__SET_AUTHORITY__BUILDER_HPP_
#define AGV_INTERFACES__SRV__DETAIL__SET_AUTHORITY__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "agv_interfaces/srv/detail/set_authority__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace agv_interfaces
{

namespace srv
{

namespace builder
{

class Init_SetAuthority_Request_requested_by
{
public:
  explicit Init_SetAuthority_Request_requested_by(::agv_interfaces::srv::SetAuthority_Request & msg)
  : msg_(msg)
  {}
  ::agv_interfaces::srv::SetAuthority_Request requested_by(::agv_interfaces::srv::SetAuthority_Request::_requested_by_type arg)
  {
    msg_.requested_by = std::move(arg);
    return std::move(msg_);
  }

private:
  ::agv_interfaces::srv::SetAuthority_Request msg_;
};

class Init_SetAuthority_Request_authority
{
public:
  Init_SetAuthority_Request_authority()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_SetAuthority_Request_requested_by authority(::agv_interfaces::srv::SetAuthority_Request::_authority_type arg)
  {
    msg_.authority = std::move(arg);
    return Init_SetAuthority_Request_requested_by(msg_);
  }

private:
  ::agv_interfaces::srv::SetAuthority_Request msg_;
};

}  // namespace builder

}  // namespace srv

template<typename MessageType>
auto build();

template<>
inline
auto build<::agv_interfaces::srv::SetAuthority_Request>()
{
  return agv_interfaces::srv::builder::Init_SetAuthority_Request_authority();
}

}  // namespace agv_interfaces


namespace agv_interfaces
{

namespace srv
{

namespace builder
{

class Init_SetAuthority_Response_reason
{
public:
  explicit Init_SetAuthority_Response_reason(::agv_interfaces::srv::SetAuthority_Response & msg)
  : msg_(msg)
  {}
  ::agv_interfaces::srv::SetAuthority_Response reason(::agv_interfaces::srv::SetAuthority_Response::_reason_type arg)
  {
    msg_.reason = std::move(arg);
    return std::move(msg_);
  }

private:
  ::agv_interfaces::srv::SetAuthority_Response msg_;
};

class Init_SetAuthority_Response_accepted
{
public:
  Init_SetAuthority_Response_accepted()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_SetAuthority_Response_reason accepted(::agv_interfaces::srv::SetAuthority_Response::_accepted_type arg)
  {
    msg_.accepted = std::move(arg);
    return Init_SetAuthority_Response_reason(msg_);
  }

private:
  ::agv_interfaces::srv::SetAuthority_Response msg_;
};

}  // namespace builder

}  // namespace srv

template<typename MessageType>
auto build();

template<>
inline
auto build<::agv_interfaces::srv::SetAuthority_Response>()
{
  return agv_interfaces::srv::builder::Init_SetAuthority_Response_accepted();
}

}  // namespace agv_interfaces


namespace agv_interfaces
{

namespace srv
{

namespace builder
{

class Init_SetAuthority_Event_response
{
public:
  explicit Init_SetAuthority_Event_response(::agv_interfaces::srv::SetAuthority_Event & msg)
  : msg_(msg)
  {}
  ::agv_interfaces::srv::SetAuthority_Event response(::agv_interfaces::srv::SetAuthority_Event::_response_type arg)
  {
    msg_.response = std::move(arg);
    return std::move(msg_);
  }

private:
  ::agv_interfaces::srv::SetAuthority_Event msg_;
};

class Init_SetAuthority_Event_request
{
public:
  explicit Init_SetAuthority_Event_request(::agv_interfaces::srv::SetAuthority_Event & msg)
  : msg_(msg)
  {}
  Init_SetAuthority_Event_response request(::agv_interfaces::srv::SetAuthority_Event::_request_type arg)
  {
    msg_.request = std::move(arg);
    return Init_SetAuthority_Event_response(msg_);
  }

private:
  ::agv_interfaces::srv::SetAuthority_Event msg_;
};

class Init_SetAuthority_Event_info
{
public:
  Init_SetAuthority_Event_info()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_SetAuthority_Event_request info(::agv_interfaces::srv::SetAuthority_Event::_info_type arg)
  {
    msg_.info = std::move(arg);
    return Init_SetAuthority_Event_request(msg_);
  }

private:
  ::agv_interfaces::srv::SetAuthority_Event msg_;
};

}  // namespace builder

}  // namespace srv

template<typename MessageType>
auto build();

template<>
inline
auto build<::agv_interfaces::srv::SetAuthority_Event>()
{
  return agv_interfaces::srv::builder::Init_SetAuthority_Event_info();
}

}  // namespace agv_interfaces

#endif  // AGV_INTERFACES__SRV__DETAIL__SET_AUTHORITY__BUILDER_HPP_
