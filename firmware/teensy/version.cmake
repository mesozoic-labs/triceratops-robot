# Writes what git calls the checkout into a header:  cmake -D header=... -P version.cmake
# It runs with every build, so that the board can always say which files it was made from.
find_package(Git QUIET)
set(version "unknown")
if(Git_FOUND)
  execute_process(COMMAND ${GIT_EXECUTABLE} describe --always --dirty --tags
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
