# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.16)
project(windwiz_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY meshes urdf launch rviz
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_description test/test_description.py
    TIMEOUT 120
  )
endif()

install(FILES
  ../LICENSE
  ../NOTICE
  ../THIRD_PARTY_NOTICES.md
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
