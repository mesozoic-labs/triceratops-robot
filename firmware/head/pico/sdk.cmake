# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

# Raspberry Pi's software kit (SDK) for the Pico 2. If PICO_SDK_PATH does not say where one is, it is fetched from
# GitHub into build/pico-sdk, once.
set(PICO_BOARD pico2 CACHE STRING "The controller on the head board")
set(HEAD_SDK_TAG 2.2.0)
set(HEAD_SDK_COMMIT a1438dff1d38bd9c65dbd693f0e5db4b9ae91779)

if(NOT PICO_SDK_PATH AND DEFINED ENV{PICO_SDK_PATH})
  set(PICO_SDK_PATH $ENV{PICO_SDK_PATH})
endif()
if(NOT PICO_SDK_PATH)
  set(PICO_SDK_PATH ${CMAKE_CURRENT_SOURCE_DIR}/build/pico-sdk)
  find_package(Git REQUIRED)
  if(NOT EXISTS ${PICO_SDK_PATH}/lib/tinyusb/src/tusb.h)
    message(STATUS "Fetching the Pico SDK ${HEAD_SDK_TAG} from GitHub")
    file(REMOVE_RECURSE ${PICO_SDK_PATH})
    execute_process(COMMAND ${GIT_EXECUTABLE} clone --quiet --depth 1 --branch ${HEAD_SDK_TAG}
                            https://github.com/raspberrypi/pico-sdk.git ${PICO_SDK_PATH} COMMAND_ERROR_IS_FATAL ANY)
    execute_process(COMMAND ${GIT_EXECUTABLE} submodule --quiet update --init --depth 1 lib/tinyusb
                    WORKING_DIRECTORY ${PICO_SDK_PATH} COMMAND_ERROR_IS_FATAL ANY)
  endif()
  execute_process(COMMAND ${GIT_EXECUTABLE} rev-parse HEAD WORKING_DIRECTORY ${PICO_SDK_PATH}
                  OUTPUT_VARIABLE commit OUTPUT_STRIP_TRAILING_WHITESPACE)
  if(NOT commit STREQUAL HEAD_SDK_COMMIT)
    message(FATAL_ERROR "${PICO_SDK_PATH} is not version ${HEAD_SDK_TAG} (${HEAD_SDK_COMMIT}). Delete it and try again")
  endif()
endif()
include(${PICO_SDK_PATH}/pico_sdk_init.cmake)
