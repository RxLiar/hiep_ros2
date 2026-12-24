# generated from rosidl_cmake/cmake/rosidl_cmake_aggregate_target-extras.cmake.in

# Create a convenience aggregate target agv_interfaces::agv_interfaces
# that links all generated interface targets, so downstream packages can use
# a single modern CMake target name instead of ${agv_interfaces_TARGETS}.
if(agv_interfaces_TARGETS AND NOT TARGET agv_interfaces::agv_interfaces)
  add_library(agv_interfaces::agv_interfaces INTERFACE IMPORTED)
  set_target_properties(agv_interfaces::agv_interfaces PROPERTIES
    INTERFACE_LINK_LIBRARIES "${agv_interfaces_TARGETS}")
endif()
