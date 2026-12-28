# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

add_executable(trike_tests
  main.cpp
  test_bench.cpp
  test_calibration.cpp
  test_faults.cpp
  test_kinematics.cpp
  test_legs.cpp
  test_limits.cpp
  test_link.cpp
  test_rmd.cpp
  test_runaway.cpp
  test_sim.cpp
  test_states.cpp
  test_teensy.cpp
  ../teensy/can_port.cpp)
target_include_directories(trike_tests PRIVATE ../teensy)
target_link_libraries(trike_tests PRIVATE trike_sim doctest::doctest)
target_compile_definitions(trike_tests PRIVATE DOCTEST_CONFIG_TREAT_CHAR_STAR_AS_STRING
                           $<$<BOOL:${TRIKE_SANITIZE}>:TRIKE_SANITIZED>)

foreach(suite rmd link kinematics calibration memory simulator states arming faults failures runaway bench access limits
              legs teensy)
  add_test(NAME ${suite} COMMAND trike_tests --test-suite=${suite} --minimal)
endforeach()

# The virtual board as a program, through its port, in real time.
find_package(Python3 3.10 COMPONENTS Interpreter)
if(Python3_FOUND)
  add_test(NAME port
           COMMAND Python3::Interpreter ${CMAKE_CURRENT_SOURCE_DIR}/test_virtual_board.py $<TARGET_FILE:virtual_board>)
  set_tests_properties(port PROPERTIES PROCESSORS 2 TIMEOUT 300)  # two programs that need their time
  add_test(NAME documents COMMAND Python3::Interpreter ${CMAKE_CURRENT_SOURCE_DIR}/test_documents.py)
  set_tests_properties(documents PROPERTIES SKIP_RETURN_CODE 77)
endif()
