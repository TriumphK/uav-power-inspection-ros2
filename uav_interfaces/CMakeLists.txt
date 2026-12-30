cmake_minimum_required(VERSION 3.8)
project(uav_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Setpoint.msg"
  "msg/AutopilotState.msg"
  "msg/UavState.msg"
  "msg/FormationSlot.msg"
  "msg/FormationReference.msg"
  "msg/Waypoint.msg"
  "msg/LandingPad.msg"
  "msg/PadDetection.msg"
  "msg/InspectionResult.msg"
  "srv/UavCommand.srv"
  "srv/FleetCommand.srv"
  "srv/Inspect.srv"
  "srv/Scan.srv"
  "action/FlyPath.action"
  DEPENDENCIES geometry_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
