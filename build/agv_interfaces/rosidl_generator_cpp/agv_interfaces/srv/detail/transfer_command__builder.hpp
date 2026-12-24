// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from agv_interfaces:srv/TransferCommand.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "agv_interfaces/srv/transfer_command.hpp"


#ifndef AGV_INTERFACES__SRV__DETAIL__TRANSFER_COMMAND__BUILDER_HPP_
#define AGV_INTERFACES__SRV__DETAIL__TRANSFER_COMMAND__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "agv_interfaces/srv/detail/transfer_command__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace agv_interfaces
{

namespace srv
{

namespace builder
{

class Init_TransferCommand_Request_timeout_s
{
public:
  explicit Init_TransferCommand_Request_timeout_s(::agv_interfaces::srv::TransferCommand_Request & msg)
  : msg_(msg)
  {}
  ::agv_interfaces::srv::TransferCommand_Request timeout_s(::agv_interfaces::srv::TransferCommand_Request::_timeout_s_type arg)
  {
    msg_.timeout_s = std::move(arg);
    return std::move(msg_);
  }

private:
  ::agv_interfaces::srv::TransferCommand_Request msg_;
};

class Init_TransferCommand_Request_pallet_id
{
public:
  explicit Init_TransferCommand_Request_pallet_id(::agv_interfaces::srv::TransferCommand_Request & msg)
  : msg_(msg)
  {}
  Init_TransferCommand_Request_timeout_s pallet_id(::agv_interfaces::srv::TransferCommand_Request::_pallet_id_type arg)
  {
    msg_.pallet_id = std::move(arg);
    return Init_TransferCommand_Request_timeout_s(msg_);
  }

private:
  ::agv_interfaces::srv::TransferCommand_Request msg_;
};

class Init_TransferCommand_Request_action
{
public:
  explicit Init_TransferCommand_Request_action(::agv_interfaces::srv::TransferCommand_Request & msg)
  : msg_(msg)
  {}
  Init_TransferCommand_Request_pallet_id action(::agv_interfaces::srv::TransferCommand_Request::_action_type arg)
  {
    msg_.action = std::move(arg);
    return Init_TransferCommand_Request_pallet_id(msg_);
  }

private:
  ::agv_interfaces::srv::TransferCommand_Request msg_;
};

class Init_TransferCommand_Request_station_id
{
public:
  explicit Init_TransferCommand_Request_station_id(::agv_interfaces::srv::TransferCommand_Request & msg)
  : msg_(msg)
  {}
  Init_TransferCommand_Request_action station_id(::agv_interfaces::srv::TransferCommand_Request::_station_id_type arg)
  {
    msg_.station_id = std::move(arg);
    return Init_TransferCommand_Request_action(msg_);
  }

private:
  ::agv_interfaces::srv::TransferCommand_Request msg_;
};

class Init_TransferCommand_Request_order_id
{
public:
  Init_TransferCommand_Request_order_id()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_TransferCommand_Request_station_id order_id(::agv_interfaces::srv::TransferCommand_Request::_order_id_type arg)
  {
    msg_.order_id = std::move(arg);
    return Init_TransferCommand_Request_station_id(msg_);
  }

private:
  ::agv_interfaces::srv::TransferCommand_Request msg_;
};

}  // namespace builder

}  // namespace srv

template<typename MessageType>
auto build();

template<>
inline
auto build<::agv_interfaces::srv::TransferCommand_Request>()
{
  return agv_interfaces::srv::builder::Init_TransferCommand_Request_order_id();
}

}  // namespace agv_interfaces


namespace agv_interfaces
{

namespace srv
{

namespace builder
{

class Init_TransferCommand_Response_reason
{
public:
  explicit Init_TransferCommand_Response_reason(::agv_interfaces::srv::TransferCommand_Response & msg)
  : msg_(msg)
  {}
  ::agv_interfaces::srv::TransferCommand_Response reason(::agv_interfaces::srv::TransferCommand_Response::_reason_type arg)
  {
    msg_.reason = std::move(arg);
    return std::move(msg_);
  }

private:
  ::agv_interfaces::srv::TransferCommand_Response msg_;
};

class Init_TransferCommand_Response_accepted
{
public:
  Init_TransferCommand_Response_accepted()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_TransferCommand_Response_reason accepted(::agv_interfaces::srv::TransferCommand_Response::_accepted_type arg)
  {
    msg_.accepted = std::move(arg);
    return Init_TransferCommand_Response_reason(msg_);
  }

private:
  ::agv_interfaces::srv::TransferCommand_Response msg_;
};

}  // namespace builder

}  // namespace srv

template<typename MessageType>
auto build();

template<>
inline
auto build<::agv_interfaces::srv::TransferCommand_Response>()
{
  return agv_interfaces::srv::builder::Init_TransferCommand_Response_accepted();
}

}  // namespace agv_interfaces


namespace agv_interfaces
{

namespace srv
{

namespace builder
{

class Init_TransferCommand_Event_response
{
public:
  explicit Init_TransferCommand_Event_response(::agv_interfaces::srv::TransferCommand_Event & msg)
  : msg_(msg)
  {}
  ::agv_interfaces::srv::TransferCommand_Event response(::agv_interfaces::srv::TransferCommand_Event::_response_type arg)
  {
    msg_.response = std::move(arg);
    return std::move(msg_);
  }

private:
  ::agv_interfaces::srv::TransferCommand_Event msg_;
};

class Init_TransferCommand_Event_request
{
public:
  explicit Init_TransferCommand_Event_request(::agv_interfaces::srv::TransferCommand_Event & msg)
  : msg_(msg)
  {}
  Init_TransferCommand_Event_response request(::agv_interfaces::srv::TransferCommand_Event::_request_type arg)
  {
    msg_.request = std::move(arg);
    return Init_TransferCommand_Event_response(msg_);
  }

private:
  ::agv_interfaces::srv::TransferCommand_Event msg_;
};

class Init_TransferCommand_Event_info
{
public:
  Init_TransferCommand_Event_info()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_TransferCommand_Event_request info(::agv_interfaces::srv::TransferCommand_Event::_info_type arg)
  {
    msg_.info = std::move(arg);
    return Init_TransferCommand_Event_request(msg_);
  }

private:
  ::agv_interfaces::srv::TransferCommand_Event msg_;
};

}  // namespace builder

}  // namespace srv

template<typename MessageType>
auto build();

template<>
inline
auto build<::agv_interfaces::srv::TransferCommand_Event>()
{
  return agv_interfaces::srv::builder::Init_TransferCommand_Event_info();
}

}  // namespace agv_interfaces

#endif  // AGV_INTERFACES__SRV__DETAIL__TRANSFER_COMMAND__BUILDER_HPP_
