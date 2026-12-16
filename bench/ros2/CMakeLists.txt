# Standalone ROS 2 package, not part of the main build. See docs/benchmarks.md.
cmake_minimum_required(VERSION 3.20)
project(ihrs_ros2_bench CXX C)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  msg/Bench64.msg msg/Bench4096.msg msg/Bench32768.msg)
rosidl_get_typesupport_target(typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)

add_executable(ros2_bench ros2_bench.cpp)
target_include_directories(ros2_bench PRIVATE ..)
target_link_libraries(ros2_bench PRIVATE rclcpp::rclcpp ${typesupport})
install(TARGETS ros2_bench DESTINATION lib/${PROJECT_NAME})

ament_package()
