cmake_minimum_required(VERSION 3.8)
project(insta360_link_ros_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(sensor_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/Capture.srv"
  "srv/RecordStart.srv"
  "srv/RecordStop.srv"
  "srv/PreviewLease.srv"
  "srv/DecodedFrames.srv"
  "msg/Status.msg"
  "srv/PtzCommand.srv"
  "msg/CaptureView.msg"
  "msg/CaptureViewResult.msg"
  "srv/CaptureViews.srv"
  DEPENDENCIES sensor_msgs
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
