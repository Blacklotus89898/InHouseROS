# Applications. Every executable is named after its single source file.
#
#   tools/   operator tools
#   demos/   one folder per library being demonstrated

function(ihrs_add_app source)
  get_filename_component(name ${source} NAME_WE)
  add_executable(${name} ${source})
  target_link_libraries(${name} PRIVATE ${ARGN})
endfunction()

# --- Tools ------------------------------------------------------------------
ihrs_add_app(tools/bridge.cpp ihrs::bridge)
ihrs_add_app(tools/ihrs.cpp ihrs::ipc)
target_sources(ihrs PRIVATE tools/launch.cpp)
if(IHRS_INSTALL)
  install(TARGETS ihrs) # not `bridge`: Linux has a command of that name (iproute2)
endif()

# --- Core: in-process pub/sub -----------------------------------------------
ihrs_add_app(demos/core/odometry_node.cpp ihrs::core)

# --- IPC: shared memory -----------------------------------------------------
foreach(demo shm_publisher shm_subscriber struct_publisher struct_subscriber)
  ihrs_add_app(demos/ipc/${demo}.cpp ihrs::ipc)
endforeach()

# --- Bridge: typed topics over UDP ------------------------------------------
ihrs_add_app(demos/bridge/udp_sender.cpp ihrs::bridge)
ihrs_add_app(demos/bridge/udp_receiver.cpp ihrs::bridge)

# --- Transport --------------------------------------------------------------
ihrs_add_app(demos/transport/tcp_sender.cpp ihrs::ipc ihrs::transport)
ihrs_add_app(demos/transport/tcp_receiver.cpp ihrs::ipc ihrs::transport)

# Optional transports: skipped when the dependency is missing
if(IHRS_WITH_ZMQ)
  find_path(CPPZMQ_INCLUDE_DIR zmq.hpp)
  find_library(ZMQ_LIBRARY NAMES zmq)
  if(CPPZMQ_INCLUDE_DIR AND ZMQ_LIBRARY)
    foreach(demo zmq_demo_publisher zmq_demo_subscriber)
      ihrs_add_app(demos/transport/${demo}.cpp ${ZMQ_LIBRARY} Threads::Threads)
      target_include_directories(${demo} PRIVATE ${CPPZMQ_INCLUDE_DIR})
    endforeach()
  else()
    message(STATUS "cppzmq/libzmq not found; ZeroMQ demos disabled")
  endif()
endif()

if(IHRS_WITH_MQTT)
  find_path(PAHO_CPP_INCLUDE_DIR mqtt/async_client.h)
  find_library(PAHO_CPP_LIBRARY NAMES paho-cpp paho-mqttpp3)
  if(PAHO_CPP_INCLUDE_DIR AND PAHO_CPP_LIBRARY)
    foreach(demo mqtt_demo_publisher mqtt_demo_subscriber)
      ihrs_add_app(demos/transport/${demo}.cpp ${PAHO_CPP_LIBRARY} Threads::Threads)
      target_include_directories(${demo} PRIVATE ${PAHO_CPP_INCLUDE_DIR})
    endforeach()
  else()
    message(WARNING "IHRS_WITH_MQTT is ON but Paho C++ was not found; MQTT demos disabled")
  endif()
endif()

if(TARGET ihrs::transport_webrtc)
  foreach(demo webrtc_demo_caller webrtc_demo_callee)
    ihrs_add_app(demos/transport/${demo}.cpp ihrs::transport_webrtc)
  endforeach()
  foreach(demo webrtc_pub webrtc_sub)
    ihrs_add_app(demos/transport/${demo}.cpp ihrs::ipc ihrs::transport_webrtc)
  endforeach()
endif()
