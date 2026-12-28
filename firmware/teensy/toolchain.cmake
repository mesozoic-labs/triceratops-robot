# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

# The compiler for the Teensy 4.1: NXP i.MX RT1062, an Arm Cortex-M7 at 600 MHz with a double-precision FPU.
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR cortex-m7)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)  # CMake's own test programs cannot be linked without a board

foreach(tool gcc g++ objcopy size)
  string(TOUPPER "TRIKE_ARM_${tool}" variable)
  string(REPLACE "+" "X" variable "${variable}")
  find_program(${variable} arm-none-eabi-${tool})
  if(NOT ${variable})
    message(FATAL_ERROR "arm-none-eabi-${tool} is not in the PATH. See docs/guide/07-flash-the-teensy.md")
  endif()
endforeach()
set(CMAKE_C_COMPILER ${TRIKE_ARM_GCC})
set(CMAKE_CXX_COMPILER ${TRIKE_ARM_GXX})
set(CMAKE_ASM_COMPILER ${TRIKE_ARM_GCC})

set(cpu "-mcpu=cortex-m7 -mthumb -mfloat-abi=hard -mfpu=fpv5-d16")
set(CMAKE_C_FLAGS_INIT "${cpu} -ffunction-sections -fdata-sections")
set(CMAKE_CXX_FLAGS_INIT "${CMAKE_C_FLAGS_INIT} -fno-exceptions -fno-rtti -fno-threadsafe-statics -felide-constructors")
set(CMAKE_ASM_FLAGS_INIT "${cpu} -x assembler-with-cpp")
set(CMAKE_EXE_LINKER_FLAGS_INIT "${cpu} -Wl,--gc-sections,--relax")
