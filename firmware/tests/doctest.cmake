# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

# doctest comes from the system (Ubuntu: doctest-dev, Homebrew: doctest) or, if it is not there, from GitHub.
find_package(doctest 2.4 QUIET)
if(NOT doctest_FOUND)
  include(FetchContent)
  set(DOCTEST_WITH_TESTS OFF CACHE INTERNAL "")
  set(DOCTEST_WITH_MAIN_IN_STATIC_LIB OFF CACHE INTERNAL "")
  set(DOCTEST_NO_INSTALL ON CACHE INTERNAL "")
  FetchContent_Declare(doctest GIT_REPOSITORY https://github.com/doctest/doctest.git
                       GIT_TAG ae7a13539fb71f270b87eb2e874fbac80bc8dda2)  # v2.4.11
  FetchContent_MakeAvailable(doctest)
endif()
