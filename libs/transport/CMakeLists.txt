# ihrs::transport - pluggable transports over a common PacketSender interface
#
# Always built: TCP / UDP (POSIX sockets, header PacketSender interface)
# Optional:     WebRTC (IHRS_WITH_WEBRTC) as ihrs::transport_webrtc

set(IHRS_TRANSPORT_SOURCES
    src/tcp_sender.cpp
    src/tcp_receiver.cpp
    src/udp_sender.cpp
    src/udp_receiver.cpp
)

add_library(ihrs_transport ${IHRS_TRANSPORT_SOURCES})
add_library(ihrs::transport ALIAS ihrs_transport)

target_include_directories(ihrs_transport PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_compile_features(ihrs_transport PUBLIC cxx_std_20)
target_link_libraries(ihrs_transport PUBLIC Threads::Threads $<BUILD_INTERFACE:ihrs_warnings>)
target_link_libraries(ihrs_transport PRIVATE ihrs::core)
ihrs_install_library(transport)

# WebRTC data channels live in their own target so ihrs::transport never pulls
# in libdatachannel. ZeroMQ and MQTT have no library wrapper yet, only demos.
if(IHRS_WITH_WEBRTC)
  find_package(LibDataChannel QUIET)
  if(LibDataChannel_FOUND)
    add_library(ihrs_transport_webrtc src/webrtc_caller.cpp src/webrtc_callee.cpp)
    add_library(ihrs::transport_webrtc ALIAS ihrs_transport_webrtc)
    target_include_directories(ihrs_transport_webrtc PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
    target_link_libraries(ihrs_transport_webrtc
      PUBLIC LibDataChannel::LibDataChannel Threads::Threads ihrs_warnings_legacy)
    # The log, without its strict warnings (see cmake/IhrsWarnings.cmake).
    target_link_libraries(ihrs_transport_webrtc PRIVATE ihrs::core)
    set_target_properties(ihrs_transport_webrtc PROPERTIES IHRS_RELAXED_WARNINGS ON)
  else()
    message(WARNING "IHRS_WITH_WEBRTC is ON but LibDataChannel was not found; WebRTC disabled")
  endif()
endif()
