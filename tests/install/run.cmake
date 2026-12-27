# Installs the build tree BUILD_DIR under WORK_DIR, then builds and runs a
# separate project against it.
file(REMOVE_RECURSE "${WORK_DIR}")

function(run)
  execute_process(COMMAND ${ARGV} COMMAND_ERROR_IS_FATAL ANY)
endfunction()

run("${CMAKE_COMMAND}" --install "${BUILD_DIR}" --prefix "${WORK_DIR}/prefix")
string(REGEX MATCH "^[0-9]+" major "${VERSION}")
math(EXPR next_major "${major} + 1")
run("${CMAKE_COMMAND}" -S "${CMAKE_CURRENT_LIST_DIR}" -B "${WORK_DIR}/build"
    "-DWANT_VERSION=${major}.0" "-DCMAKE_PREFIX_PATH=${WORK_DIR}/prefix" "-DCMAKE_CXX_COMPILER=${CXX_COMPILER}"
    "-DCMAKE_CXX_FLAGS=${CXX_FLAGS}" "-DCMAKE_BUILD_TYPE=${BUILD_TYPE}")
run("${CMAKE_COMMAND}" --build "${WORK_DIR}/build")
run("${WORK_DIR}/build/consumer")
# Another major version may break the API: the package must refuse it.
execute_process(COMMAND "${CMAKE_COMMAND}" -S "${CMAKE_CURRENT_LIST_DIR}"
    -B "${WORK_DIR}/build-next-major" "-DWANT_VERSION=${next_major}.0"
    "-DCMAKE_PREFIX_PATH=${WORK_DIR}/prefix" "-DCMAKE_CXX_COMPILER=${CXX_COMPILER}"
    RESULT_VARIABLE next_major_result OUTPUT_QUIET ERROR_QUIET)
if(next_major_result EQUAL 0)
  message(FATAL_ERROR "find_package(InHouseROS ${next_major}.0) accepted ${VERSION}")
endif()
if(EXPECT_TOOL)
  run("${WORK_DIR}/prefix/bin/ihrs" topic list)
endif()
