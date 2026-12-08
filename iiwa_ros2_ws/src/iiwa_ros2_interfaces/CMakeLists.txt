cmake_minimum_required(VERSION 3.8)
project(iiwa_ros2_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/IiwaState.msg"
  "srv/MoveJoint.srv"
  "srv/MoveCartesian.srv"
  "srv/SetSpeed.srv"
  "srv/SetPayload.srv"
  "srv/SetTcp.srv"
  "srv/SetControlMode.srv"
  "srv/SetFreedrive.srv"
  "srv/SetForce.srv"
  "srv/SetForceLimits.srv"
  "srv/SetForceStop.srv"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
