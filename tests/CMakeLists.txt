include(GoogleTest)

# Core middleware tests
add_executable(ihrs_core_tests
    core/test_broker.cpp
    core/test_version.cpp
    core/test_executor.cpp
    core/test_event_source.cpp
    core/test_context_timers.cpp
    core/test_typed.cpp
    core/test_log.cpp
)
target_link_libraries(ihrs_core_tests PRIVATE ihrs::core GTest::gtest_main)
add_executable(log_writer core/log_writer.cpp)
target_link_libraries(log_writer PRIVATE ihrs::core)
target_compile_definitions(ihrs_core_tests PRIVATE LOG_WRITER="$<TARGET_FILE:log_writer>"
    IHRS_EXPECTED_VERSION="${PROJECT_VERSION}")
add_dependencies(ihrs_core_tests log_writer)
gtest_discover_tests(ihrs_core_tests TIMEOUT 60)
# Again as on kernels before 5.16, which lack futex_waitv().
add_test(NAME NoFutexWaitv.Core COMMAND ihrs_core_tests --gtest_filter=EventSource*:Executor*)
set_tests_properties(NoFutexWaitv.Core PROPERTIES TIMEOUT 60 ENVIRONMENT IHRS_NO_FUTEX_WAITV=1)

# Transport (TCP/UDP loopback) tests
add_executable(ihrs_transport_tests
    transport/test_sockets.cpp
    transport/test_framing.cpp
)
target_link_libraries(ihrs_transport_tests PRIVATE ihrs::transport GTest::gtest_main)
gtest_discover_tests(ihrs_transport_tests TIMEOUT 60)

# Shared-memory IPC tests
add_executable(ihrs_ipc_tests
    ipc/test_shm_segment.cpp
    ipc/test_shm_ring.cpp
    ipc/test_ring_info.cpp
    ipc/test_public_headers.cpp
)
target_link_libraries(ihrs_ipc_tests PRIVATE ihrs::ipc GTest::gtest_main)
gtest_discover_tests(ihrs_ipc_tests TIMEOUT 60)

# Bridge (typed topics <-> SHM/UDP) integration tests
add_executable(ihrs_bridge_tests
    bridge/test_bridge.cpp
)
target_link_libraries(ihrs_bridge_tests PRIVATE ihrs::bridge GTest::gtest_main)
gtest_discover_tests(ihrs_bridge_tests TIMEOUT 60)
add_test(NAME NoFutexWaitv.Bridge COMMAND ihrs_bridge_tests --gtest_filter=ShmRing*)
set_tests_properties(NoFutexWaitv.Bridge PROPERTIES
    TIMEOUT 60 ENVIRONMENT IHRS_NO_FUTEX_WAITV=1 RUN_SERIAL TRUE)

# Algorithm library tests
add_executable(ihrs_algo_tests
    algo/test_math.cpp
    algo/test_pid.cpp
    algo/test_occupancy_grid.cpp
    algo/test_planners.cpp
    algo/test_elevation_map.cpp
    algo/test_traversability.cpp
    algo/test_reach_arm.cpp
    algo/test_bumps.cpp
    algo/test_state_machine.cpp
)
# ihrs::core for the log in test_state_machine.cpp, without its strict warnings.
target_link_libraries(ihrs_algo_tests PRIVATE ihrs::algo ihrs::core GTest::gtest_main)
set_target_properties(ihrs_algo_tests PROPERTIES IHRS_RELAXED_WARNINGS ON)
gtest_discover_tests(ihrs_algo_tests TIMEOUT 60)

# Tool tests
add_executable(ihrs_tool_tests tools/test_field_format.cpp tools/test_bag.cpp
               tools/test_launch.cpp)
target_include_directories(ihrs_tool_tests PRIVATE ${PROJECT_SOURCE_DIR}/apps/tools)
target_link_libraries(ihrs_tool_tests PRIVATE ihrs::ipc GTest::gtest_main)
if(TARGET ihrs)
  target_sources(ihrs_tool_tests PRIVATE tools/test_ihrs_tool.cpp)
  add_executable(launch_beater tools/launch_beater.cpp)
  target_link_libraries(launch_beater PRIVATE ihrs::ipc)
  target_compile_definitions(ihrs_tool_tests PRIVATE IHRS_TOOL="$<TARGET_FILE:ihrs>"
                             LAUNCH_BEATER="$<TARGET_FILE:launch_beater>"
                             LOG_WRITER="$<TARGET_FILE:log_writer>")
  add_dependencies(ihrs_tool_tests ihrs launch_beater log_writer)
endif()
gtest_discover_tests(ihrs_tool_tests TIMEOUT 60)

# Installing, and using the installed package from another project
if(IHRS_INSTALL)
  add_test(NAME Install.UsableFromAnotherProject COMMAND ${CMAKE_COMMAND}
      "-DBUILD_DIR=${PROJECT_BINARY_DIR}"
      "-DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}/install-test"
      "-DCXX_COMPILER=${CMAKE_CXX_COMPILER}"
      "-DCXX_FLAGS=${CMAKE_CXX_FLAGS}"
      "-DBUILD_TYPE=${CMAKE_BUILD_TYPE}"
      "-DEXPECT_TOOL=${IHRS_BUILD_APPS}"
      "-DVERSION=${PROJECT_VERSION}"
      -P ${CMAKE_CURRENT_SOURCE_DIR}/install/run.cmake)
  set_tests_properties(Install.UsableFromAnotherProject PROPERTIES TIMEOUT 120)
endif()
