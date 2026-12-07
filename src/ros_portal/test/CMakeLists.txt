#
# Copyright 2026 LiveKit
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

if(NOT BUILD_TESTING)
  return()
endif()

find_package(ament_cmake_gtest REQUIRED)
find_package(ament_cmake_pytest REQUIRED)
find_package(ament_lint_auto REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rcutils REQUIRED)
find_package(launch_testing_ament_cmake REQUIRED)
find_package(statistics_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(test_msgs REQUIRED)

ament_add_pytest_test(
  ros_portal_launch_test
  launch/test_ros_portal_launch.py
)
ament_add_pytest_test(
  ros_portal_local_launch_test
  launch/test_ros_portal_local_launch.py
)

# Offline regression checks for capture release artifact selection.
add_test(NAME ros_portal_sdk_configuration_tests
  COMMAND "${CMAKE_COMMAND}"
    "-DTEST_ROOT=${CMAKE_CURRENT_BINARY_DIR}/sdk-configuration-test"
    -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/sdk_configuration_test.cmake"
)

add_launch_test(
  launch/test_ros_portal_component.py
  TARGET ros_portal_component_runtime_test
  TIMEOUT 60
)

# ---------------------------------------------------------------------------
# Unit tests
# ---------------------------------------------------------------------------
file(GLOB UNIT_TEST_SOURCES
  "${CMAKE_CURRENT_SOURCE_DIR}/unit/*.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/unit/introspection/*.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/unit/cli/*.cpp"
)
list(SORT UNIT_TEST_SOURCES)

if(UNIT_TEST_SOURCES)
  ament_auto_add_gtest(ros_portal_unit_tests
    SKIP_LINKING_MAIN_LIBRARIES
    ${UNIT_TEST_SOURCES}
  )
endif()

if(TARGET ros_portal_unit_tests)
  target_compile_definitions(ros_portal_unit_tests PRIVATE BUILD_TESTING=1
    ROS_PORTAL_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/fixtures")
  target_include_directories(ros_portal_unit_tests PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/common"
    "${PROJECT_SOURCE_DIR}/src"
  )
  target_link_libraries(ros_portal_unit_tests
    ros_portal_lib
  )
  medkit_target_dependencies(ros_portal_unit_tests nav_msgs rcutils std_srvs test_msgs)
  livekit_set_runtime_rpath(ros_portal_unit_tests)
endif()

# Each integration Portal owns its SDK in a fresh process.
ament_auto_add_executable(ros_portal_test_process common/portal_process_main.cpp)
target_link_libraries(ros_portal_test_process ros_portal_lib)
medkit_target_dependencies(ros_portal_test_process std_srvs)
livekit_set_runtime_rpath(ros_portal_test_process)

# ---------------------------------------------------------------------------
# Integration tests
# ---------------------------------------------------------------------------
file(GLOB INTEGRATION_TEST_SOURCES
  "${CMAKE_CURRENT_SOURCE_DIR}/integration/*_e2e.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/integration/*_test.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/integration/cli/*_e2e.cpp"
  "${CMAKE_CURRENT_SOURCE_DIR}/integration/cli/*_test.cpp"
)
list(SORT INTEGRATION_TEST_SOURCES)

if(INTEGRATION_TEST_SOURCES)
  ament_auto_add_gtest(ros_portal_integration_tests
    ${INTEGRATION_TEST_SOURCES}
  )
endif()

if(TARGET ros_portal_integration_tests)
  target_include_directories(ros_portal_integration_tests PRIVATE
    "${PROJECT_SOURCE_DIR}/src"
    "${CMAKE_CURRENT_SOURCE_DIR}/common"
  )
  medkit_target_dependencies(ros_portal_integration_tests statistics_msgs std_srvs)
  target_link_libraries(ros_portal_integration_tests
    ros_portal_lib
  )
  target_compile_definitions(ros_portal_integration_tests PRIVATE
    ROS_PORTAL_TEST_PROCESS="$<TARGET_FILE:ros_portal_test_process>"
  )
  add_dependencies(ros_portal_integration_tests ros_portal_test_process)
  livekit_set_runtime_rpath(ros_portal_integration_tests)
  set_tests_properties(ros_portal_integration_tests PROPERTIES
    TIMEOUT 240
  )
endif()

# ---------------------------------------------------------------------------
# Opt-in connection-fault integration test
#
# This target deliberately disrupts only connections routed through its own
# loopback proxy. It is named separately so the existing unit/integration CTest
# regexes and CI jobs do not select it. The test also skips unless explicitly
# enabled through ROS_PORTAL_RUN_CONNECTION_FAULT_TESTS=1.
# ---------------------------------------------------------------------------
ament_auto_add_gtest(ros_portal_connection_fault_tests
  connection/connection_fault_e2e_test.cpp
)
if(TARGET ros_portal_connection_fault_tests)
  target_include_directories(ros_portal_connection_fault_tests PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/common"
    "${CMAKE_CURRENT_SOURCE_DIR}/integration"
  )
  medkit_target_dependencies(ros_portal_connection_fault_tests diagnostic_msgs std_srvs)
  target_link_libraries(ros_portal_connection_fault_tests
    ros_portal_lib
  )
  target_compile_definitions(ros_portal_connection_fault_tests PRIVATE
    ROS_PORTAL_TEST_PROCESS="$<TARGET_FILE:ros_portal_test_process>"
  )
  add_dependencies(ros_portal_connection_fault_tests ros_portal_test_process)
  livekit_set_runtime_rpath(ros_portal_connection_fault_tests)
  set_tests_properties(ros_portal_connection_fault_tests PROPERTIES
    LABELS "integration;connection_fault;opt_in"
    RUN_SERIAL TRUE
    TIMEOUT 120
  )
endif()

# ---------------------------------------------------------------------------
# Standalone integration executable
# ---------------------------------------------------------------------------
ament_auto_add_executable(livekit_connect_node
  integration/livekit_connect_node.cpp
)
target_link_libraries(livekit_connect_node
  "${LIVEKIT_CORE_TARGET}"
  ${LIVEKIT_EXTRA_LINK_LIBS}
)
livekit_set_runtime_rpath(livekit_connect_node)

# ---------------------------------------------------------------------------
# Lint
# ---------------------------------------------------------------------------
set(ament_cmake_copyright_FOUND TRUE)
list(APPEND AMENT_LINT_AUTO_EXCLUDE
  ament_cmake_uncrustify
  ament_cmake_clang_format
  ament_cmake_cpplint
)
ament_lint_auto_find_test_dependencies()
