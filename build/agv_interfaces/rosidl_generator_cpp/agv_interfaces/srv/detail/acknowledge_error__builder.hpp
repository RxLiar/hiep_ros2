// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from agv_interfaces:srv/AcknowledgeError.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/srv/acknowledge_error.hpp"


#ifndef AGV_INTERFACES__SRV__DETAIL__ACKNOWLEDGE_ERROR__BUILDER_HPP_
#define AGV_INTERFACES__SRV__DETAIL__ACKNOWLEDGE_ERROR__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "agv_interfaces/srv/detail/acknowledge_error__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace agv_interfaces
{

namespace srv
{

namespace builder
{

class Init_AcknowledgeError_Request_operator_name
{
public:
  explicit Init_AcknowledgeError_Request_operator_name(::agv_interfaces::srv::AcknowledgeError_Request & msg)
  : msg_(msg)
  {}
  ::agv_interfaces::srv::AcknowledgeError_Request operator_name(::agv_interfaces::srv::AcknowledgeError_Request::_operator_name_type arg)
  {
    msg_.operator_name = std::move(arg);
    return std::move(msg_);
  }

private:
  ::agv_interfaces::srv::AcknowledgeError_Request msg_;
};

class Init_AcknowledgeError_Request_code
{
public:
  Init_AcknowledgeError_Request_code()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_AcknowledgeError_Request_operator_name code(::agv_interfaces::srv::AcknowledgeError_Request::_code_type arg)
  {
    msg_.code = std::move(arg);
    return Init_AcknowledgeError_Request_operator_name(msg_);
  }

private:
  ::agv_interfaces::srv::AcknowledgeError_Request msg_;
};

}  // namespace builder

}  // namespace srv

template<typename MessageType>
auto build();

template<>
inline
auto build<::agv_interfaces::srv::AcknowledgeError_Request>()
{
  return agv_interfaces::srv::builder::Init_AcknowledgeError_Request_code();
}

}  // namespace agv_interfaces


namespace agv_interfaces
{

namespace srv
{

namespace builder
{

class Init_AcknowledgeError_Response_reason
{
public:
  explicit Init_AcknowledgeError_Response_reason(::agv_interfaces::srv::AcknowledgeError_Response & msg)
  : msg_(msg)
  {}
  ::agv_interfaces::srv::AcknowledgeError_Response reason(::agv_interfaces::srv::AcknowledgeError_Response::_reason_type arg)
  {
    msg_.reason = std::move(arg);
    return std::move(msg_);
  }

private:
  ::agv_interfaces::srv::AcknowledgeError_Response msg_;
};

class Init_AcknowledgeError_Response_accepted
{
public:
  Init_AcknowledgeError_Response_accepted()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_AcknowledgeError_Response_reason accepted(::agv_interfaces::srv::AcknowledgeError_Response::_accepted_type arg)
  {
    msg_.accepted = std::move(arg);
    return Init_AcknowledgeError_Response_reason(msg_);
  }

private:
  ::agv_interfaces::srv::AcknowledgeError_Response msg_;
};

}  // namespace builder

}  // namespace srv

template<typename MessageType>
auto build();

template<>
inline
auto build<::agv_interfaces::srv::AcknowledgeError_Response>()
{
  return agv_interfaces::srv::builder::Init_AcknowledgeError_Response_accepted();
}

}  // namespace agv_interfaces


namespace agv_interfaces
{

namespace srv
{

namespace builder
{

class Init_AcknowledgeError_Event_response
{
public:
  explicit Init_AcknowledgeError_Event_response(::agv_interfaces::srv::AcknowledgeError_Event & msg)
  : msg_(msg)
  {}
  ::agv_interfaces::srv::AcknowledgeError_Event response(::agv_interfaces::srv::AcknowledgeError_Event::_response_type arg)
  {
    msg_.response = std::move(arg);
    return std::move(msg_);
  }

private:
  ::agv_interfaces::srv::AcknowledgeError_Event msg_;
};

class Init_AcknowledgeError_Event_request
{
public:
  explicit Init_AcknowledgeError_Event_request(::agv_interfaces::srv::AcknowledgeError_Event & msg)
  : msg_(msg)
  {}
  Init_AcknowledgeError_Event_response request(::agv_interfaces::srv::AcknowledgeError_Event::_request_type arg)
  {
    msg_.request = std::move(arg);
    return Init_AcknowledgeError_Event_response(msg_);
  }

private:
  ::agv_interfaces::srv::AcknowledgeError_Event msg_;
};

class Init_AcknowledgeError_Event_info
{
public:
  Init_AcknowledgeError_Event_info()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_AcknowledgeError_Event_request info(::agv_interfaces::srv::AcknowledgeError_Event::_info_type arg)
  {
    msg_.info = std::move(arg);
    return Init_AcknowledgeError_Event_request(msg_);
  }

private:
  ::agv_interfaces::srv::AcknowledgeError_Event msg_;
};

}  // namespace builder

}  // namespace srv

template<typename MessageType>
auto build();

template<>
inline
auto build<::agv_interfaces::srv::AcknowledgeError_Event>()
{
  return agv_interfaces::srv::builder::Init_AcknowledgeError_Event_info();
}

}  // namespace agv_interfaces

#endif  // AGV_INTERFACES__SRV__DETAIL__ACKNOWLEDGE_ERROR__BUILDER_HPP_
