cmake_minimum_required(VERSION 3.8)
project(its_interfaces)

find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TruckState.msg"
  "msg/TrafficVehicle.msg"
  "msg/TrafficArray.msg"
  "msg/Waypoint.msg"
  "msg/PlannedRoute.msg"
  "msg/LaneDecision.msg"
  "msg/ControlCommand.msg"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
