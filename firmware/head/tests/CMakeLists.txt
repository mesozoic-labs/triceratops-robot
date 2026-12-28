# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

add_executable(trike-head-tests
  main.cpp
  faces.cpp
  test_anything.cpp
  test_ear.cpp
  test_eyes.cpp
  test_faults.cpp
  test_language.cpp
  test_legs.cpp
  test_life.cpp
  test_motion.cpp
  test_new_servos.cpp
  test_people.cpp
  test_states.cpp
  test_store.cpp)
target_compile_options(trike-head-tests PRIVATE ${HEAD_WARNINGS})
target_compile_definitions(trike-head-tests PRIVATE DOCTEST_CONFIG_TREAT_CHAR_STAR_AS_STRING)
target_link_libraries(trike-head-tests PRIVATE trike_head_world doctest::doctest)

# The legs' own code for their link, to see that neither side takes a packet of the other for its own
set(LEGS ${CMAKE_SOURCE_DIR}/../core)
if(EXISTS ${LEGS}/src/link.cpp)
  add_library(legs_link STATIC ${LEGS}/src/link.cpp)
  target_include_directories(legs_link SYSTEM PUBLIC ${LEGS}/include)
  target_sources(trike-head-tests PRIVATE test_other_link.cpp)
  target_link_libraries(trike-head-tests PRIVATE legs_link)
  add_test(NAME other_link COMMAND trike-head-tests "--test-suite=other link" --minimal)
endif()

foreach(suite anything ear eyes faults language legs life motion people states store)
  add_test(NAME ${suite} COMMAND trike-head-tests --test-suite=${suite} --minimal)
endforeach()
add_test(NAME new_servos COMMAND trike-head-tests "--test-suite=new servos" --minimal)

if(TARGET trike-head-sim)
  # The Python side against the firmware, over its port and in real time. And the generator.
  add_test(NAME computer COMMAND Python3::Interpreter ${CMAKE_CURRENT_SOURCE_DIR}/test_computer.py
           $<TARGET_FILE:trike-head-sim>)
  add_test(NAME description COMMAND Python3::Interpreter ${CMAKE_CURRENT_SOURCE_DIR}/test_description.py)
  add_test(NAME ready COMMAND Python3::Interpreter ${CMAKE_CURRENT_SOURCE_DIR}/../make_ready.py --check)
  set_tests_properties(computer description PROPERTIES SKIP_RETURN_CODE 77)
endif()
