# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

# trike_head_core: everything that decides anything, in plain C++17, without heap and without exceptions. The same code
# runs in the controller, in the simulated head and in the tests.
add_library(trike_head_core STATIC
  src/dxl.cpp
  src/ear.cpp
  src/eyes.cpp
  src/head.cpp
  src/joints.cpp
  src/life.cpp
  src/motion.cpp
  src/packets.cpp
  src/servos.cpp
  src/store.cpp)
target_include_directories(trike_head_core PUBLIC include)
if(NOT HEAD_PICO)  # what the head calls itself, so that a program can say with whom it talks
  target_compile_definitions(trike_head_core PRIVATE HEAD_BUILD="simulated")
endif()
target_compile_options(trike_head_core PRIVATE ${HEAD_WARNINGS} -Wconversion -Wdouble-promotion
                       $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions -fno-rtti>)
