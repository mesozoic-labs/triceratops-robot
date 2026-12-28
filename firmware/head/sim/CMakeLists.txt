# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

add_library(trike_head_world STATIC world.cpp)
target_include_directories(trike_head_world PUBLIC .)
target_compile_options(trike_head_world PRIVATE ${HEAD_WARNINGS})
target_link_libraries(trike_head_world PUBLIC trike_head_core)

if(UNIX)  # Linux and macOS. On Windows use WSL
  add_executable(trike-head-sim main.cpp)
  target_compile_options(trike-head-sim PRIVATE ${HEAD_WARNINGS})
  target_link_libraries(trike-head-sim PRIVATE trike_head_world)
  set_target_properties(trike-head-sim PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})
endif()
