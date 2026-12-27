add_library(ihrs_core src/broker.cpp src/executor.cpp src/context.cpp src/futex.cpp src/log.cpp)
add_library(ihrs::core ALIAS ihrs_core)

# ihrs/version.hpp, from the project version.
set(ihrs_generated ${CMAKE_CURRENT_BINARY_DIR}/generated/include)
configure_file(cmake/version.hpp.in ${ihrs_generated}/ihrs/version.hpp @ONLY)

target_include_directories(ihrs_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${ihrs_generated}>)
target_compile_features(ihrs_core PUBLIC cxx_std_20)
target_link_libraries(ihrs_core PUBLIC Threads::Threads $<BUILD_INTERFACE:ihrs_warnings>)
ihrs_install_library(core)
if(IHRS_INSTALL)
  install(FILES ${ihrs_generated}/ihrs/version.hpp DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/ihrs)
endif()
