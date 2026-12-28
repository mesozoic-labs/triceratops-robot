# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

# Writes what git calls the checkout into a header:  cmake -D header=... -P version.cmake
# It runs with every build, so that the board can always say which files it was made from. Seven characters, as GitHub
# shows them: chapter 7 of the guide compares the two.
find_package(Git QUIET)
set(version "unknown")
if(Git_FOUND)
  execute_process(COMMAND ${GIT_EXECUTABLE} describe --always --dirty --tags --abbrev=7
                  WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR} OUTPUT_VARIABLE described
                  OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
  if(described)
    set(version "${described}")
  endif()
endif()
set(text "#define TRIKE_VERSION \"${version}\"\n")
set(old "")
if(EXISTS ${header})
  file(READ ${header} old)
endif()
if(NOT text STREQUAL old)
  file(WRITE ${header} "${text}")
endif()
