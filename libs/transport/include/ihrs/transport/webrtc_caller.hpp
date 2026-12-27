#pragma once

#include <rtc/rtc.hpp>
#include <iostream>
#include <thread>
#include <chrono>
#include <atomic>
#include <string>
#include <mutex>
#include <queue>
#include <condition_variable>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <unistd.h>

/// Experimental: not built in CI and not covered by the 1.0 promise (docs/adr/0031).
namespace ihrs::transport {

class WebRTCCaller {
public:
    WebRTCCaller(const std::string& serverIp, int port);
    void start();                        // Start signaling and WebRTC
    void send_data(const std::string&);   // Send message over data channel
    void close();                        // Graceful shutdown

private:
    std::string serverIp;
    int port;
    int sock;
    std::shared_ptr<rtc::PeerConnection> peerConnection;
    std::shared_ptr<rtc::DataChannel> dataChannel;
    std::atomic<bool> connected;
    std::atomic<bool> dataChannelReady;
    std::atomic<bool> offerReady;
    std::atomic<bool> answerSet;
    std::mutex mtx;
    std::condition_variable cv;
    std::thread signalingThread;

    void setup_socket();
    void setup_peer_connection();
    void setup_data_channel();
    void handle_signaling();
    void wait_for_connection();

    void send_message(const std::string&);
    bool receive_message(std::string&);

    const char* state_to_string(rtc::PeerConnection::State) const;
};

} // namespace ihrs::transport
