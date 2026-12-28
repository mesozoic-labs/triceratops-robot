# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

# The virtual board and what it is made of. PC only: the pseudo-terminal needs Linux or macOS. Another project can use
# it as well:  add_subdirectory(<repository>/firmware/core trike_core), then the same with firmware/sim and trike_sim.
cmake_minimum_required(VERSION 3.22)
project(trike_sim CXX)

add_library(trike_sim STATIC can_bus.cpp plant.cpp real.cpp virtual_drive.cpp world.cpp)
target_include_directories(trike_sim PUBLIC .)
target_link_libraries(trike_sim PUBLIC trike_core)

add_executable(virtual_board virtual_board.cpp terminal.cpp)
target_link_libraries(virtual_board PRIVATE trike_sim)
