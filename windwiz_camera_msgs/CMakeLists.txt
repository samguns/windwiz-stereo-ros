# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.16)
project(windwiz_camera_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Extrinsics.msg"
  "msg/IMUInfo.msg"
  "msg/Metadata.msg"
  "msg/TimestampOffsets.msg"
  "msg/RGBD.msg"
  "srv/DeviceInfo.srv"
  DEPENDENCIES std_msgs sensor_msgs
)

ament_export_dependencies(rosidl_default_runtime)
install(FILES
  ../LICENSE
  ../NOTICE
  ../THIRD_PARTY_NOTICES.md
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
