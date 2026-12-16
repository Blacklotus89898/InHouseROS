cmake_minimum_required(VERSION 3.21)

project(InHouseROS
  VERSION 0.5.0
  DESCRIPTION "InHouseROS - lightweight robotics middleware and algorithms"
  LANGUAGES CXX
)

# ---------------------------------------------------------------------------
# Global toolchain settings
# ---------------------------------------------------------------------------
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)

list(APPEND CMAKE_MODULE_PATH ${CMAKE_CURRENT_SOURCE_DIR}/cmake)

# ---------------------------------------------------------------------------
# Options
# ---------------------------------------------------------------------------
option(IHRS_BUILD_EXAMPLES "Build library examples" ON)
option(IHRS_BUILD_APPS     "Build applications and tools" ON)
option(IHRS_BUILD_TESTS    "Build unit tests" ON)
option(IHRS_BUILD_BENCH    "Build benchmarks" ON)
option(IHRS_INSTALL        "Add install rules" ${PROJECT_IS_TOP_LEVEL})
option(IHRS_WITH_ZMQ       "Enable ZeroMQ transport" ON)
option(IHRS_WITH_MQTT      "Enable MQTT transport" OFF)
option(IHRS_WITH_WEBRTC    "Enable WebRTC transport" OFF)

include(IhrsWarnings)
include(IhrsInstall)

# ---------------------------------------------------------------------------
# Dependencies
# ---------------------------------------------------------------------------
find_package(Threads REQUIRED)

# Must precede all add_subdirectory() calls so CTest wiring is generated
if(IHRS_BUILD_TESTS)
  enable_testing()
  include(FetchContent)
  FetchContent_Declare(
    googletest
    URL https://github.com/google/googletest/archive/refs/tags/v1.14.0.zip
  )
  set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
  set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
  FetchContent_MakeAvailable(googletest)
endif()

# ---------------------------------------------------------------------------
# Libraries
# ---------------------------------------------------------------------------
add_subdirectory(libs/core)
add_subdirectory(libs/ipc)
add_subdirectory(libs/transport)
add_subdirectory(libs/bridge)
add_subdirectory(libs/algo)

ihrs_install_package() # everything above except ihrs::algo

# ---------------------------------------------------------------------------
# Applications & tests
# ---------------------------------------------------------------------------
if(IHRS_BUILD_APPS)
  add_subdirectory(apps)
endif()

if(IHRS_BUILD_BENCH)
  add_subdirectory(bench)
endif()

if(IHRS_BUILD_TESTS)
  add_subdirectory(tests)
endif()
