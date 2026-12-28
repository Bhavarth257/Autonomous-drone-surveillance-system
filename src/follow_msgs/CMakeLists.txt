cmake_minimum_required(VERSION 3.8)
project(follow_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TargetState.msg"
  "msg/MissionState.msg"
  "msg/Track.msg"
  "msg/TrackArray.msg"
  "srv/SelectTarget.srv"
  "srv/ManualCommand.srv"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
