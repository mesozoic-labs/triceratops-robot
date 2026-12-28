# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

# For a PC: the core library, the virtual board and the tests. With the toolchain file in teensy/ instead: the core
# library and the image for the Teensy. README.md shows the commands.
cmake_minimum_required(VERSION 3.22)
project(trike_firmware C CXX)

# A number that was changed in a YAML file reaches the board only through robot/generate.py.
file(STRINGS core/include/trike/robot_config.hpp generated REGEX "^// [a-z]+\\.yaml ")
foreach(source robot.yaml link.yaml)
  file(SHA256 ${CMAKE_CURRENT_SOURCE_DIR}/../robot/${source} now)
  if(NOT "// ${source} ${now}" IN_LIST generated)
    message(FATAL_ERROR "robot/${source} has changed. First run: python3 robot/generate.py")
  endif()
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/../robot/${source}
    core/include/trike/robot_config.hpp)
endforeach()

option(TRIKE_SANITIZE "Check memory and undefined behavior while running" OFF)
option(TRIKE_TESTS "Build the tests too" ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

# Code from outside this repository comes in below here, before the warnings are turned on for our own.
if(CMAKE_SYSTEM_NAME STREQUAL "Generic")
  include(teensy/teensyduino.cmake)
elseif(TRIKE_TESTS)
  include(tests/doctest.cmake)
endif()

add_compile_options(-Wall -Wextra -Wpedantic -Wshadow)
if(TRIKE_SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
  add_compile_definitions(_GLIBCXX_ASSERTIONS)  # an index past the end of a std::array stays within the object
  if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    # With these checks in the code GCC 13 warns of overflows inside std::vector that are not there.
    add_compile_options(-Wno-array-bounds -Wno-stringop-overread)
  endif()
endif()

enable_testing()
add_subdirectory(core)
target_compile_options(trike_core PRIVATE -Wconversion -Wdouble-promotion -fno-exceptions -fno-rtti)  # as on the Teensy

if(CMAKE_SYSTEM_NAME STREQUAL "Generic")
  add_subdirectory(teensy)
else()
  add_subdirectory(sim)
  if(TRIKE_TESTS)
    add_subdirectory(tests)
  endif()
endif()
