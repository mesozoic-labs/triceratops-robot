# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

# The program for the controller: build/pico/trike-head.uf2
add_executable(trike-head
  displays.cpp
  lights.cpp
  main.cpp
  memory.cpp
  senses.cpp
  servo_bus.cpp)
pico_generate_pio_header(trike-head ${CMAKE_CURRENT_SOURCE_DIR}/wires.pio)

# Painting runs from the fast memory, on the second processor
target_compile_options(trike_head_core PRIVATE -O2 -include ${CMAKE_CURRENT_SOURCE_DIR}/fast.hpp)
target_link_libraries(trike_head_core PRIVATE pico_platform_headers)
set(HEAD_BUILD "own build" CACHE STRING "How the program calls itself, up to 15 characters")
target_compile_definitions(trike_head_core PRIVATE HEAD_BUILD="${HEAD_BUILD}")

target_link_libraries(trike-head PRIVATE
  trike_head_core
  hardware_adc hardware_dma hardware_flash hardware_i2c hardware_pio hardware_pwm hardware_spi hardware_watchdog
  pico_bootrom pico_flash pico_multicore pico_stdio_usb pico_stdlib pico_unique_id)
target_compile_definitions(trike-head PRIVATE
  PICO_NO_BI_PROGRAM_BUILD_DATE=1  # the same sources give the same file on every day
  USBD_MANUFACTURER="Mesozoic Labs"
  USBD_PRODUCT="Triceratops head"
  CFG_TUD_CDC_RX_BUFSIZE=1024
  CFG_TUD_CDC_TX_BUFSIZE=2048
  PICO_STDIO_USB_STDOUT_TIMEOUT_US=2000
  # Only a request in the head's own language turns it into a drive for a new program
  PICO_STDIO_USB_ENABLE_RESET_VIA_BAUD_RATE=0
  PICO_STDIO_USB_ENABLE_RESET_VIA_VENDOR_INTERFACE=0
  PICO_FLASH_ASSERT_ON_UNSAFE=0
  PICO_CORE1_STACK_SIZE=4096
  PICO_STACK_SIZE=4096
  PICO_USE_STACK_GUARDS=1)
set_source_files_properties(displays.cpp lights.cpp main.cpp memory.cpp senses.cpp servo_bus.cpp
                            PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra;-Wshadow")
pico_enable_stdio_uart(trike-head 0)
pico_enable_stdio_usb(trike-head 1)
pico_set_program_name(trike-head "Triceratops head")
pico_set_program_url(trike-head "https://github.com/mesozoic-labs/triceratops-robot")
set_target_properties(trike-head PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}
                                 ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR})
pico_add_extra_outputs(trike-head)
