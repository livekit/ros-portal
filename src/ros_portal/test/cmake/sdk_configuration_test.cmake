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

cmake_minimum_required(VERSION 3.19)
list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_LIST_DIR}/../../cmake")
include(ConfigureLiveKitSDK)
include(LiveKitSDK)
unset(ENV{LIVEKIT_BUILD_SDK_FROM_SOURCE})

# Simulate each supported target with a cached capture bundle. No network or SDK
# checkout is needed, so the test also verifies that release builds are default.
function(check_target os processor triple digest extension)
  set(WIN32 FALSE)
  set(APPLE FALSE)
  set(UNIX FALSE)
  set(${os} TRUE)
  set(CMAKE_SYSTEM_PROCESSOR "${processor}")
  set(build_root "${TEST_ROOT}/${triple}")
  set(bundle "livekit-sdk-${triple}-capture-${LIVEKIT_SDK_VERSION}")
  file(MAKE_DIRECTORY "${build_root}/livekit-sdk/${bundle}/lib/cmake")
  foreach(variable LIVEKIT_BUILD_SDK_FROM_SOURCE LIVEKIT_SDK_SOURCE_DIR
      LIVEKIT_SDK_BUILD_JOBS LIVEKIT_SDK_SHA256)
    unset(${variable} CACHE)
  endforeach()
  livekit_configure_sdk(SOURCE_DIR "${TEST_ROOT}/missing-source" BUILD_ROOT "${build_root}")
  if(LIVEKIT_BUILD_SDK_FROM_SOURCE)
    message(FATAL_ERROR "Release SDK must be the default")
  endif()
  if(NOT LIVEKIT_SDK_INSTALL_ROOT STREQUAL "${build_root}/livekit-sdk/${bundle}")
    message(FATAL_ERROR "Incorrect capture bundle root: ${LIVEKIT_SDK_INSTALL_ROOT}")
  endif()
  if(NOT LIVEKIT_SDK_URL_USED STREQUAL
      "https://github.com/livekit/client-sdk-cpp/releases/download/v${LIVEKIT_SDK_VERSION}/${bundle}.${extension}")
    message(FATAL_ERROR "Incorrect capture asset URL: ${LIVEKIT_SDK_URL_USED}")
  endif()
  # Check the built-in checksum separately because it is local to configure_sdk.
  # Intercept the setup helper and verify its SHA256 argument.
  function(livekit_sdk_setup)
    cmake_parse_arguments(SDK "" "SHA256" "" ${ARGN})
    if(NOT SDK_SHA256 STREQUAL digest)
      message(FATAL_ERROR "Incorrect checksum for ${triple}: ${SDK_SHA256}")
    endif()
  endfunction()
  livekit_configure_sdk(SOURCE_DIR "${TEST_ROOT}/missing-source" BUILD_ROOT "${build_root}")
endfunction()

# Run each case in a subprocess so function overrides and CMake caches are isolated.
if(TARGET_CASE)
  if(TARGET_CASE STREQUAL "linux-x64")
    check_target(UNIX x86_64 ubuntu-22.04-x64
      f384d229fec2bc542c132aa53c2b81551d57d1ad5b342c25d7182bb4bd767668 tar.gz)
  elseif(TARGET_CASE STREQUAL "linux-arm64")
    check_target(UNIX aarch64 ubuntu-22.04-arm64
      9cd9a175e5fe14ff6388c48ba8d9c2ce6e9096f1b146b5021720a67f3f4254c3 tar.gz)
  elseif(TARGET_CASE STREQUAL "macos-arm64")
    check_target(APPLE arm64 macos-arm64
      be6ccf14f604260b01e4e56584de90f7f02a2194b4e9cd261122cadeb9be4417 tar.gz)
  elseif(TARGET_CASE STREQUAL "windows-x64")
    check_target(WIN32 AMD64 windows-x64
      a74a6b4f9049d91fb44b5f82e2bd76d5e3460e7f6b70ee68deaab402f2006a18 zip)
  elseif(TARGET_CASE STREQUAL "standard-cache")
    set(CMAKE_SYSTEM_PROCESSOR x86_64)
    set(WIN32 FALSE)
    set(APPLE FALSE)
    set(UNIX TRUE)
    file(MAKE_DIRECTORY "${TEST_ROOT}/standard/livekit-sdk-ubuntu-22.04-x64-1.13.0/lib/cmake")
    livekit_sdk_setup(VERSION 1.13.0 SDK_DIR "${TEST_ROOT}/standard" NO_DOWNLOAD)
  elseif(TARGET_CASE STREQUAL "macos-x64")
    set(CMAKE_SYSTEM_PROCESSOR x86_64)
    set(WIN32 FALSE)
    set(APPLE TRUE)
    livekit_sdk_setup(VERSION 1.13.0 SDK_DIR "${TEST_ROOT}/intel" NO_DOWNLOAD)
  endif()
  return()
endif()

# Check the colcon override against the default used by standalone CMake builds.
file(READ "${CMAKE_CURRENT_LIST_DIR}/../../colcon.pkg" colcon_pkg)
string(JSON args_count LENGTH "${colcon_pkg}" cmake-args)
math(EXPR last_arg "${args_count} - 1")
foreach(index RANGE ${last_arg})
  string(JSON arg GET "${colcon_pkg}" cmake-args ${index})
  if(arg MATCHES "^-DLIVEKIT_SDK_VERSION=(.*)$")
    set(colcon_version "${CMAKE_MATCH_1}")
  endif()
endforeach()
if(NOT colcon_version STREQUAL LIVEKIT_SDK_VERSION)
  message(FATAL_ERROR
    "colcon.pkg pins LiveKit SDK '${colcon_version}', expected '${LIVEKIT_SDK_VERSION}'")
endif()

file(REMOVE_RECURSE "${TEST_ROOT}")
foreach(case linux-x64 linux-arm64 macos-arm64 windows-x64 standard-cache macos-x64)
  execute_process(COMMAND "${CMAKE_COMMAND}" "-DTEST_ROOT=${TEST_ROOT}"
    "-DTARGET_CASE=${case}" -P "${CMAKE_CURRENT_LIST_FILE}"
    RESULT_VARIABLE result OUTPUT_VARIABLE output ERROR_VARIABLE error)
  if(case STREQUAL "standard-cache" OR case STREQUAL "macos-x64")
    if(result EQUAL 0 OR NOT "${error}" MATCHES "(NO_DOWNLOAD was set|Intel Macs)")
      message(FATAL_ERROR "${case} should reject the unavailable capture bundle: ${output}${error}")
    endif()
  elseif(NOT result EQUAL 0)
    message(FATAL_ERROR "${case} failed: ${output}${error}")
  endif()
endforeach()
file(REMOVE_RECURSE "${TEST_ROOT}")
message(STATUS "Capture SDK artifact selection checks passed")
