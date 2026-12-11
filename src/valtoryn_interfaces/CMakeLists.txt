cmake_minimum_required(VERSION 3.8)
project(valtoryn_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Capability.msg"
  "msg/ChassisCalibration.msg"
  "msg/ChassisInfo.msg"
  "msg/FacilityAsset.msg"
  "msg/FacilityEdge.msg"
  "msg/FacilityMap.msg"
  "msg/FacilityNode.msg"
  "msg/FacilityZone.msg"
  "msg/SafetyGateStatus.msg"
  "msg/SafetyStatus.msg"
  "srv/GetCapabilities.srv"
  "srv/GetModuleManifest.srv"
  "srv/SubmitOrder.srv"
  "srv/GetOrderStatus.srv"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
