# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

# The virtual board for the tests of the bench tools: once as the program with a port (firmware/sim), and once inside
# Python, where time runs as fast as the computer can. ../world.py builds both.
cmake_minimum_required(VERSION 3.22)
project(trike_bench_virtual CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(FIRMWARE "${CMAKE_CURRENT_SOURCE_DIR}/../../../../../firmware" CACHE PATH "the repository's firmware folder")
add_subdirectory(${FIRMWARE}/core trike_core)
add_subdirectory(${FIRMWARE}/sim trike_sim)

add_library(trike_world SHARED world_api.cpp)
target_link_libraries(trike_world PRIVATE trike_sim)
