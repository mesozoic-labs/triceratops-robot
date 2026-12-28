# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

# The Teensy's own libraries, from GitHub at fixed commits: Paul Stoffregen's core (start-up, USB, clock, pins) and SPI
# library, and FlexCAN_T4 for the three CAN controllers. To take a newer version, change the commit and test on a board.
enable_language(ASM)
include(FetchContent)
FetchContent_Declare(teensy_cores GIT_REPOSITORY https://github.com/PaulStoffregen/cores.git
                     GIT_TAG 27adf000f85619481a47233bb977b64ac41f71d8)
FetchContent_Declare(teensy_spi GIT_REPOSITORY https://github.com/PaulStoffregen/SPI.git
                     GIT_TAG 7c83d0726746b652af37319e70cd3932c253ecae)
FetchContent_Declare(flexcan_t4 GIT_REPOSITORY https://github.com/tonton81/FlexCAN_T4.git
                     GIT_TAG b928bcb2f74fdf0ccb76660f52ca1a2819ff4e2c)
message(STATUS "Fetching the Teensy libraries. Only the first time, and it needs the internet.")
FetchContent_MakeAvailable(teensy_cores teensy_spi flexcan_t4)

set(core ${teensy_cores_SOURCE_DIR}/teensy4)
file(GLOB core_sources ${core}/*.c ${core}/*.cpp ${core}/*.S)
add_library(teensyduino STATIC ${core_sources} ${teensy_spi_SOURCE_DIR}/SPI.cpp)
target_include_directories(teensyduino SYSTEM PUBLIC ${core} ${teensy_spi_SOURCE_DIR} ${flexcan_t4_SOURCE_DIR})
# The settings of the core's own Makefile for a Teensy 4.1 whose USB port is a serial port.
target_compile_definitions(teensyduino PUBLIC
  __IMXRT1062__ ARDUINO_TEENSY41 ARDUINO=10813 TEENSYDUINO=159 F_CPU=600000000 USB_SERIAL LAYOUT_US_ENGLISH)
target_compile_options(teensyduino PRIVATE -w $<$<COMPILE_LANGUAGE:CXX>:-fpermissive>)  # not our warnings to mend
set_target_properties(teensyduino PROPERTIES CXX_EXTENSIONS ON COMPILE_WARNING_AS_ERROR OFF)
target_link_options(teensyduino PUBLIC -T ${core}/imxrt1062_t41.ld)
