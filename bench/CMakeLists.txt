# Benchmarks: build with the release preset. See docs/benchmarks.md.
add_executable(ihrs_bench ihrs_bench.cpp)
target_link_libraries(ihrs_bench PRIVATE ihrs::bridge ihrs::core ihrs::ipc ihrs::transport)
