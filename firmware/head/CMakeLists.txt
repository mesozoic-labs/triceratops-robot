# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

# For a PC: the core, a simulated head and the tests. With the preset `pico`: the program for the controller.
# README.md shows the commands.
cmake_minimum_required(VERSION 3.22)

option(HEAD_PICO "Build the program for the Raspberry Pi Pico 2" OFF)
option(HEAD_SANITIZE "Check memory and undefined behavior while running" OFF)
if(HEAD_PICO)
  include(pico/sdk.cmake)
endif()
project(trike_head C CXX ASM)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

if(HEAD_PICO)
  pico_sdk_init()
else()
  include(../tests/doctest.cmake)  # code from outside comes in before the warnings are turned on for our own
  enable_testing()
endif()

set(HEAD_WARNINGS -Wall -Wextra -Wpedantic -Wshadow)
if(HEAD_SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
  add_compile_definitions(_GLIBCXX_ASSERTIONS)
endif()

add_subdirectory(core)

# Whoever changes one of the descriptions and forgets the generator would build yesterday's head. So the build asks the
# generator whenever one of these files is newer, and refuses to go on with old ones.
get_filename_component(TOP ../.. ABSOLUTE)
find_package(Python3 3.10 COMPONENTS Interpreter)
if(Python3_FOUND)
  execute_process(COMMAND ${Python3_EXECUTABLE} -c "import yaml" RESULT_VARIABLE no_yaml OUTPUT_QUIET ERROR_QUIET)
endif()
if(NOT Python3_FOUND OR no_yaml)
  message(FATAL_ERROR "Python 3.10 or newer with PyYAML is missing. On Ubuntu: sudo apt install python3-yaml")
endif()
file(GLOB GENERATOR CONFIGURE_DEPENDS generate.py write_*.py)
set(CURRENT ${CMAKE_BINARY_DIR}/generated_files_are_current)
add_custom_command(OUTPUT ${CURRENT}
  COMMAND ${Python3_EXECUTABLE} -m firmware.head.generate --check
  COMMAND ${CMAKE_COMMAND} -E touch ${CURRENT}
  WORKING_DIRECTORY ${TOP}
  DEPENDS ${GENERATOR} link.yaml head.yaml ${TOP}/robot/expression.yaml ${TOP}/robot/link.yaml
          ${TOP}/cad/head/drive.yaml core/include/head/config.hpp core/include/head/link_messages.hpp
  COMMENT "Are the generated files of today?" VERBATIM)
add_custom_target(generated_files DEPENDS ${CURRENT})
add_dependencies(trike_head_core generated_files)

if(HEAD_PICO)
  add_subdirectory(pico)
else()
  add_subdirectory(sim)
  add_subdirectory(tests)
endif()
