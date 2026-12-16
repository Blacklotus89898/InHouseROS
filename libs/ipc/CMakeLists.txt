add_library(ihrs_ipc src/shm_segment.cpp src/futex.cpp src/ring_info.cpp)
add_library(ihrs::ipc ALIAS ihrs_ipc)

target_include_directories(ihrs_ipc PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_compile_features(ihrs_ipc PUBLIC cxx_std_20)
target_link_libraries(ihrs_ipc PUBLIC Threads::Threads $<BUILD_INTERFACE:ihrs_warnings>)
ihrs_install_library(ipc)
