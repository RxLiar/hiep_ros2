cmake_minimum_required(VERSION 3.8)
project(agv_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ConfigInfo.msg"
  "msg/ErrorEvent.msg"
  "msg/ActiveErrors.msg"
  "msg/CommLink.msg"
  "msg/CommHealth.msg"
  "msg/WheelCommand.msg"
  "msg/WheelState.msg"
  "msg/ModeState.msg"
  "msg/Heartbeat.msg"
  "msg/MissionState.msg"
  "msg/PioState.msg"
  "msg/PlcIoState.msg"
  "msg/PlcState.msg"
  "msg/PlcCmdResult.msg"
  "msg/BmsState.msg"
  "srv/SetMode.srv"
  "srv/SetAuthority.srv"
  "srv/AcknowledgeError.srv"
  "srv/SoftEstop.srv"
  "srv/TransferCommand.srv"
  DEPENDENCIES builtin_interfaces std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
