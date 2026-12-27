#pragma once

#include <rtc/rtc.hpp>
#include <string>
#include <atomic>
#include <mutex>
#include <thread>
#include <condition_variable>
#include <memory>
#include <queue>

/// Experimental: not built in CI and not covered by the 1.0 promise (docs/adr/0031).
namespace ihrs::transport {

class WebRTCCallee {
public:
    explicit WebRTCCallee(int signalingPort = 9000);
    ~WebRTCCallee();

    void run();
    void send_data(const std::string& msg);
    bool try_get_received_data(std::string& outMsg);
    std::string wait_and_get_received_data();

private:
    const int SIGNALING_PORT;
    rtc::Configuration config;
    std::shared_ptr<rtc::PeerConnection> pc;
    std::shared_ptr<rtc::DataChannel> dc;

    std::atomic<bool> connected;
    std::atomic<bool> dataChannelReady;
    std::atomic<bool> answerReady;

    int server_sock;
    int sock;

    std::mutex mtx;
    std::condition_variable cv;
    std::thread signalingThread;

    std::mutex recvMutex;
    std::queue<std::string> recvQueue;

    void setup_peer_connection();
    void setup_signaling_server();
    void signaling_loop();
    void send_message(const std::string& msg);
    bool receive_message(std::string& out);
    const char* state_to_string(rtc::PeerConnection::State state) const;
};

} // namespace ihrs::transport
