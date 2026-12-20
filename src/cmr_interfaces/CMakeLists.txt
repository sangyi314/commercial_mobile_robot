cmake_minimum_required(VERSION 3.16)
project(cmr_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME} "srv/DeliveryCommand.srv" "srv/FakeControl.srv" "msg/ExecutionIdentity.msg" "msg/GateState.msg" "msg/StopReport.msg" "srv/ExecutionLease.srv"
  "msg/Detection.msg" "msg/DetectionArray.msg" "msg/Track.msg" "msg/TrackArray.msg"
  "msg/PredictionPoint.msg" "msg/Prediction.msg" "msg/PredictionArray.msg"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
