# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

# trike_core: everything that decides anything, in plain C++17. Used by the Teensy, the virtual board, the tests and,
# for the link, by the ROS 2 driver:  add_subdirectory(<repository>/firmware/core trike_core), then link trike_core.
cmake_minimum_required(VERSION 3.22)
project(trike_core CXX)

add_library(trike_core STATIC
  src/calibration.cpp
  src/controller.cpp
  src/controller_drives.cpp
  src/drive.cpp
  src/kinematics.cpp
  src/link.cpp
  src/rmd.cpp)
target_include_directories(trike_core PUBLIC include)
target_compile_features(trike_core PUBLIC cxx_std_17)
set_target_properties(trike_core PROPERTIES CXX_EXTENSIONS OFF)
if(NOT CMAKE_SYSTEM_NAME STREQUAL "Generic")
  # So that a shared library, such as a ROS 2 plugin, can contain it. On the Teensy this would go wrong: such code finds
  # its variables through a table that the Teensy's start-up code does not fill.
  set_target_properties(trike_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
endif()
