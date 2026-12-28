# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

# The program for the Teensy 4.1. Every build ends with trike.hex and a report of the memory it needs.
set(version ${CMAKE_CURRENT_BINARY_DIR}/version.hpp)
add_custom_target(version COMMAND ${CMAKE_COMMAND} -D header=${version} -P ${CMAKE_CURRENT_SOURCE_DIR}/version.cmake
                  BYPRODUCTS ${version} VERBATIM)

add_executable(trike main.cpp can.cpp can_port.cpp load_cell.cpp teensy_board.cpp)
set_target_properties(trike PROPERTIES SUFFIX .elf RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR} CXX_EXTENSIONS ON)
target_link_libraries(trike PRIVATE trike_core teensyduino)
target_include_directories(trike PRIVATE ${CMAKE_CURRENT_BINARY_DIR})
add_dependencies(trike version)

set(hex ${CMAKE_BINARY_DIR}/trike.hex)
add_custom_command(TARGET trike POST_BUILD
  COMMAND ${TRIKE_ARM_OBJCOPY} -O ihex -R .eeprom $<TARGET_FILE:trike> ${hex}
  COMMAND ${CMAKE_COMMAND} -D size=${TRIKE_ARM_SIZE} -D elf=$<TARGET_FILE:trike> -D report=${CMAKE_BINARY_DIR}/size.txt
          -P ${CMAKE_CURRENT_SOURCE_DIR}/size.cmake
  VERBATIM)

# Runs the image in an emulated Teensy. Skipped without the Python packages unicorn and pyyaml.
find_package(Python3 3.10 COMPONENTS Interpreter)
if(Python3_FOUND)
  add_test(NAME image COMMAND Python3::Interpreter ${CMAKE_SOURCE_DIR}/tests/test_image.py ${CMAKE_BINARY_DIR})
  set_tests_properties(image PROPERTIES SKIP_RETURN_CODE 77)
endif()

# cmake --build --preset flash
find_program(TEENSY_LOADER NAMES teensy_loader_cli teensy-loader-cli)
if(TEENSY_LOADER)
  # -s asks a Teensy that runs this program to start its boot loader, on Linux only. -w waits for its button.
  add_custom_target(flash COMMAND ${TEENSY_LOADER} --mcu=TEENSY41 -s -w -v ${hex} USES_TERMINAL VERBATIM)
else()
  add_custom_target(flash
    COMMAND ${CMAKE_COMMAND} -E echo "teensy_loader_cli is not in the PATH. Install it and start from the build again,"
    COMMAND ${CMAKE_COMMAND} -E echo "or open ${hex} with the Teensy Loader app."
    COMMAND ${CMAKE_COMMAND} -E false VERBATIM)
endif()
add_dependencies(flash trike)
