# A separate project that uses an installed InHouseROS. Built by run.cmake.
cmake_minimum_required(VERSION 3.21)
project(UsesInHouseROS LANGUAGES CXX)

# run.cmake asks for <major>.0: any later minor of the same major must do.
find_package(InHouseROS ${WANT_VERSION} REQUIRED)

# Our warning flags are our business, not our users'.
foreach(lib core ipc transport bridge algo)
  get_target_property(options ihrs::${lib} INTERFACE_COMPILE_OPTIONS)
  get_target_property(links ihrs::${lib} INTERFACE_LINK_LIBRARIES)
  if(options OR "${links}" MATCHES "warnings")
    message(FATAL_ERROR "ihrs::${lib} passes on compile options: ${options} ${links}")
  endif()
endforeach()

add_executable(consumer main.cpp)
target_link_libraries(consumer PRIVATE ihrs::bridge ihrs::algo)
