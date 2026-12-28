# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.22)
project(trike_description NONE)

find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

get_filename_component(OUTLINES ${CMAKE_CURRENT_SOURCE_DIR}/../../../simulation/meshes.json ABSOLUTE)
if(NOT EXISTS ${OUTLINES})
  message(FATAL_ERROR "This package needs ${OUTLINES}. Build ros2_ws where it is, inside the repository.")
endif()
set(MESHES ${CMAKE_CURRENT_BINARY_DIR}/meshes)
add_custom_command(OUTPUT ${MESHES}/ball.stl
  COMMAND Python3::Interpreter ${CMAKE_CURRENT_SOURCE_DIR}/scripts/make_meshes.py ${OUTLINES} ${MESHES}
  DEPENDS scripts/make_meshes.py ${OUTLINES})
add_custom_target(meshes ALL DEPENDS ${MESHES}/ball.stl)

install(DIRECTORY urdf launch rviz ${MESHES} DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_description test ENV TRIKE_MESHES=${MESHES} TIMEOUT 120)
endif()

ament_package()
