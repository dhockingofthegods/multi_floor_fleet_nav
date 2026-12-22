cmake_minimum_required(VERSION 3.8)
project(amr_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LocalizationHealth.msg"
  "msg/SafetyState.msg"
  "msg/FleetDirective.msg"
  "msg/VdaOrder.msg"
  "msg/VdaInstantAction.msg"
  "msg/VdaRobotState.msg"
  "msg/FleetOrderStatus.msg"
  "msg/FleetSnapshot.msg"
  "srv/VerifyFloor.srv"
  "srv/RequestPassage.srv"
  "srv/DumpBlackbox.srv"
  "srv/InjectFault.srv"
  "srv/SubmitDeliveryOrder.srv"
  "srv/CancelOrder.srv"
  "srv/AcquireElevator.srv"
  "action/GlobalRelocalize.action"
  DEPENDENCIES std_msgs geometry_msgs action_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
