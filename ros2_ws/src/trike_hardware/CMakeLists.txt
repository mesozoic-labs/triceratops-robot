# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.22)
project(trike_hardware CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(ament_cmake REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_srvs REQUIRED)

# The board, the simulator and this driver share the code for the link. It lies beside the workspace.
get_filename_component(FIRMWARE ${CMAKE_CURRENT_SOURCE_DIR}/../../../firmware ABSOLUTE)
if(NOT EXISTS ${FIRMWARE}/core/CMakeLists.txt)
  message(FATAL_ERROR "This package needs ${FIRMWARE}. Build ros2_ws where it is, inside the repository.")
endif()

# A number that was changed in a YAML file reaches the code only through robot/generate.py.
get_filename_component(ROBOT ${CMAKE_CURRENT_SOURCE_DIR}/../../../robot ABSOLUTE)
file(STRINGS generated_from.txt generated)
foreach(source robot.yaml link.yaml)
  file(SHA256 ${ROBOT}/${source} now)
  if(NOT "${source} ${now}" IN_LIST generated)
    message(FATAL_ERROR "robot/${source} has changed. First run: python3 robot/generate.py")
  endif()
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${ROBOT}/${source} generated_from.txt)
endforeach()

add_subdirectory(${FIRMWARE}/core trike_core EXCLUDE_FROM_ALL)
add_subdirectory(${FIRMWARE}/sim trike_sim)

set(needs trike_core ${diagnostic_msgs_TARGETS} ${std_srvs_TARGETS} diagnostic_updater::diagnostic_updater
  hardware_interface::hardware_interface pluginlib::pluginlib rclcpp::rclcpp rclcpp_lifecycle::rclcpp_lifecycle)
add_library(trike_hardware SHARED src/board.cpp src/trike_system.cpp)
target_include_directories(trike_hardware PRIVATE include)
target_compile_options(trike_hardware PRIVATE -Wall -Wextra -Wpedantic -Wshadow)
target_link_libraries(trike_hardware PRIVATE ${needs})
pluginlib_export_plugin_description_file(hardware_interface trike_hardware.xml)

install(TARGETS trike_hardware LIBRARY DESTINATION lib)
install(TARGETS virtual_board RUNTIME DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_joint test/test_joint.cpp)
  target_include_directories(test_joint PRIVATE include)
  target_link_libraries(test_joint trike_core)

  foreach(test board driver)
    ament_add_gtest(test_${test} test/test_${test}.cpp src/board.cpp TIMEOUT 120
      ENV VIRTUAL_BOARD=$<TARGET_FILE:virtual_board>)
    target_include_directories(test_${test} PRIVATE include)
    target_compile_options(test_${test} PRIVATE -Wall -Wextra -Wpedantic -Wshadow)
    target_link_libraries(test_${test} ${needs})
    add_dependencies(test_${test} virtual_board)
  endforeach()
endif()

ament_package()
