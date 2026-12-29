# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.16)
project(windwiz_camera)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(WIN32)
  add_compile_definitions(NOMINMAX WIN32_LEAN_AND_MEAN _USE_MATH_DEFINES)
  set(CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS ON)
endif()
if(MSVC)
  add_compile_options(/utf-8 /bigobj)
elseif(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(image_transport REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(stereo_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(windwiz_camera_msgs REQUIRED)
find_package(windwiz_cam REQUIRED)
find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc calib3d)

if(NOT TARGET wwc::windwiz_cam_depth)
  message(FATAL_ERROR "libwindwiz-cam must be built with -DWINDWIZ_CAM_BUILD_DEPTH=ON")
endif()

set(dependency_targets
  rclcpp::rclcpp
  rclcpp_components::component
  rclcpp_lifecycle::rclcpp_lifecycle
  image_transport::image_transport
  ${sensor_msgs_TARGETS}
  ${stereo_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${diagnostic_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  tf2::tf2
  tf2_ros::tf2_ros
  ${tf2_msgs_TARGETS}
  rosbag2_cpp::rosbag2_cpp
  ${windwiz_camera_msgs_TARGETS}
)

set(sources
  src/camera_node.cpp
  src/calibration.cpp
  src/timestamps.cpp
  src/messages.cpp
  src/rectifier.cpp
)

add_library(windwiz_camera_component SHARED ${sources})
target_include_directories(windwiz_camera_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(windwiz_camera_component ${dependency_targets} wwc::windwiz_cam wwc::windwiz_cam_depth ${OpenCV_LIBS})
target_include_directories(windwiz_camera_component PUBLIC ${OpenCV_INCLUDE_DIRS})
rclcpp_components_register_node(windwiz_camera_component
  PLUGIN "windwiz_camera::CameraNode"
  EXECUTABLE windwiz_camera_component_node
)

add_executable(windwiz_camera_lifecycle_node src/windwiz_camera_lifecycle_node.cpp)
target_link_libraries(windwiz_camera_lifecycle_node windwiz_camera_component)
target_link_libraries(windwiz_camera_lifecycle_node rclcpp::rclcpp rclcpp_lifecycle::rclcpp_lifecycle)

add_executable(windwiz_camera_node src/windwiz_camera_node.cpp)
target_link_libraries(windwiz_camera_node windwiz_camera_component)
target_link_libraries(windwiz_camera_node rclcpp::rclcpp)

# Find libwindwiz_cam at runtime from the directory where its imported library was found.
get_target_property(_wwc_location wwc::windwiz_cam IMPORTED_LOCATION)
if(NOT _wwc_location)
  get_target_property(_wwc_location wwc::windwiz_cam IMPORTED_LOCATION_RELEASE)
endif()
if(_wwc_location AND NOT WIN32)
  get_filename_component(_wwc_libdir "${_wwc_location}" DIRECTORY)
  set_target_properties(windwiz_camera_component windwiz_camera_node windwiz_camera_lifecycle_node PROPERTIES
    INSTALL_RPATH "${_wwc_libdir}"
  )
endif()

install(TARGETS windwiz_camera_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS windwiz_camera_node windwiz_camera_lifecycle_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  add_library(windwiz_camera_helpers STATIC
    src/calibration.cpp
    src/timestamps.cpp
    src/messages.cpp
  )
  target_include_directories(windwiz_camera_helpers PUBLIC include)
  target_link_libraries(windwiz_camera_helpers ${dependency_targets} wwc::windwiz_cam wwc::windwiz_cam_depth)

  ament_add_gtest(test_timestamps test/test_timestamps.cpp)
  target_link_libraries(test_timestamps windwiz_camera_helpers)

  ament_add_gtest(test_calibration test/test_calibration.cpp)
  target_link_libraries(test_calibration windwiz_camera_helpers)

  ament_add_gtest(test_messages test/test_messages.cpp)
  target_link_libraries(test_messages windwiz_camera_helpers)

  ament_add_pytest_test(test_topic_contract test/test_topic_contract.py)
endif()

install(FILES
  ../LICENSE
  ../NOTICE
  ../THIRD_PARTY_NOTICES.md
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
