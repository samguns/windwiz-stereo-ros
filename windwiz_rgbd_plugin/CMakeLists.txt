# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.16)
project(windwiz_rgbd_plugin)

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
find_package(windwiz_camera_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

find_package(rviz_common QUIET)
find_package(pluginlib QUIET)
find_package(Qt6 QUIET COMPONENTS Widgets)

set(plugin_dependencies_found FALSE)
if(rviz_common_FOUND AND pluginlib_FOUND AND Qt6_FOUND)
  set(plugin_dependencies_found TRUE)
endif()

add_library(windwiz_rgbd_image STATIC src/rgbd_image.cpp)
target_include_directories(windwiz_rgbd_image PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(windwiz_rgbd_image ${sensor_msgs_TARGETS})
set_target_properties(windwiz_rgbd_image PROPERTIES POSITION_INDEPENDENT_CODE ON)

if(plugin_dependencies_found)
  set(CMAKE_AUTOMOC ON)
  add_library(windwiz_rgbd_plugin SHARED
    src/rgbd_display.cpp
    include/windwiz_rgbd_plugin/rgbd_display.hpp
  )
  target_include_directories(windwiz_rgbd_plugin PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )
  target_link_libraries(windwiz_rgbd_plugin
    windwiz_rgbd_image
    ${windwiz_camera_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
    rviz_common::rviz_common
    pluginlib::pluginlib
    Qt6::Widgets
  )

  install(TARGETS windwiz_rgbd_plugin
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
  )
  install(DIRECTORY include/ DESTINATION include)
  install(FILES plugins_description.xml DESTINATION share/${PROJECT_NAME})
  pluginlib_export_plugin_description_file(rviz_common plugins_description.xml)
else()
  message(WARNING
    "windwiz_rgbd_plugin: RViz2 build dependencies (rviz_common, pluginlib, Qt6 Widgets) "
    "were not found. The RGB-D display plugin will not be built. Install ros-lyrical-rviz-common, "
    "ros-lyrical-rviz2, and qt6-base-dev to build it.")
endif()

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_rgbd_image test/test_rgbd_image.cpp)
  target_link_libraries(test_rgbd_image windwiz_rgbd_image)
endif()

install(FILES
  ../LICENSE
  ../NOTICE
  ../THIRD_PARTY_NOTICES.md
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
