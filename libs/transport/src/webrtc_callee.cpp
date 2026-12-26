#include "ihrs/transport/webrtc_callee.hpp"
#include <ihrs/core/log.hpp>
#include <chrono>
#include <thread>
#include <queue>
#include <stdexcept>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

namespace ihrs::transport {

WebRTCCallee::WebRTCCallee(int signalingPort)
    : SIGNALING_PORT(signalingPort), connected(false), dataChannelReady(false), answerReady(false), server_sock(-1), sock(-1) {
    rtc::InitLogger(rtc::LogLevel::Info);

    config.iceServers.emplace_back("stun:stun.l.google.com:19302");
    config.portRangeBegin = 10000;
    config.portRangeEnd = 10100;

    pc = std::make_shared<rtc::PeerConnection>(config);
    setup_peer_connection();
}

WebRTCCallee::~WebRTCCallee() {
    close(sock);
    close(server_sock);
    if (signalingThread.joinable()) signalingThread.join();
    if (pc) pc->close();
}

void WebRTCCallee::run() {
    setup_signaling_server();
    signalingThread = std::thread([this]() { signaling_loop(); });

    {
        std::unique_lock<std::mutex> lock(mtx);
        if (!cv.wait_for(lock, std::chrono::seconds(30), [&]() { return connected.load(); })) {
            core::log::error("webrtc callee: timeout waiting for connection");
            return;
        }
    }

    if (connected) {
        core::log::info("webrtc callee: connection established, waiting for the data channel");
        {
            std::unique_lock<std::mutex> lock(mtx);
            if (!cv.wait_for(lock, std::chrono::seconds(10), [&]() { return dataChannelReady.load(); })) {
                core::log::error("webrtc callee: timeout waiting for data channel");
            }
        }

        std::this_thread::sleep_for(std::chrono::seconds(10));

        // if (dataChannelReady && dc && dc->isOpen()) {
        //     for (int i = 0; i < 5; ++i) {
        //         std::string msg = "Hello from callee #" + std::to_string(i);
        //         dc->send(msg);
        //         core::log::debug("webrtc callee: sent: %s", msg.c_str());
        //         std::this_thread::sleep_for(std::chrono::seconds(1));
        //     }
        // }
    }

    // core::log::info("webrtc callee: shutdown complete");
}

void WebRTCCallee::send_data(const std::string& msg) {
    if (dc && dc->isOpen()) {
        dc->send(msg);
        core::log::debug("webrtc callee: sent data: %s", msg.c_str());
    } else {
        core::log::warn("webrtc callee: data channel not open yet");
    }
}

void WebRTCCallee::setup_peer_connection() {
    pc->onLocalCandidate([this](rtc::Candidate candidate) {
        send_message("candidate:" + std::string(candidate));
        core::log::debug("webrtc callee: sent ICE candidate to caller");
    });

    pc->onStateChange([this](rtc::PeerConnection::State state) {
        core::log::debug("webrtc callee: state changed: %s", state_to_string(state));
        connected = (state == rtc::PeerConnection::State::Connected);
        cv.notify_all();
    });

    pc->onLocalDescription([this](rtc::Description description) {
        send_message("answer:" + std::string(description));
        core::log::debug("webrtc callee: sent answer SDP to caller");
        answerReady = true;
        cv.notify_all();
    });

    pc->onDataChannel([this](std::shared_ptr<rtc::DataChannel> channel) {
        core::log::info("webrtc callee: data channel received");
        dc = channel;

        dc->onOpen([this]() {
            core::log::info("webrtc callee: data channel open");
            dataChannelReady = true;
            cv.notify_all();
        });

        dc->onMessage([this](rtc::message_variant msg) {
            std::visit([this](auto&& data) {
                using T = std::decay_t<decltype(data)>;
                if constexpr (std::is_same_v<T, std::string>) {
                    {
                        std::lock_guard<std::mutex> lock(recvMutex);
                        recvQueue.push(data);
                    }
                    cv.notify_all();

                    core::log::debug("webrtc callee: received message: %s", data.c_str());
                    std::string response = "Callee echo: " + data;
                    if (dc && dc->isOpen()) {
                        dc->send(response);
                        core::log::debug("webrtc callee: sent transformed message: %s", response.c_str());
                    }
                } else if constexpr (std::is_same_v<T, rtc::binary>) {
                    core::log::debug("webrtc callee: received binary message, size: %zu", data.size());
                }
            }, msg);
        });
    });
}

void WebRTCCallee::setup_signaling_server() {
    server_sock = socket(AF_INET, SOCK_STREAM, 0);
    if (server_sock < 0) throw std::runtime_error("socket failed");

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port = htons(SIGNALING_PORT);

    if (bind(server_sock, (sockaddr*)&addr, sizeof(addr)) < 0) throw std::runtime_error("bind failed");
    if (listen(server_sock, 1) < 0) throw std::runtime_error("listen failed");

    core::log::debug("webrtc callee: waiting for caller connection");
    sock = accept(server_sock, nullptr, nullptr);
    if (sock < 0) throw std::runtime_error("accept failed");
    core::log::info("webrtc callee: caller connected");
}

void WebRTCCallee::signaling_loop() {
    std::string msg;
    while (receive_message(msg)) {
        if (msg.rfind("offer:", 0) == 0) {
            rtc::Description desc(msg.substr(6), rtc::Description::Type::Offer);
            pc->setRemoteDescription(desc);
            core::log::debug("webrtc callee: received and set offer SDP");
            pc->setLocalDescription();
        } else if (msg.rfind("candidate:", 0) == 0) {
            rtc::Candidate candidate(msg.substr(10));
            pc->addRemoteCandidate(candidate);
            core::log::debug("webrtc callee: received and added ICE candidate");
        }
    }
}

void WebRTCCallee::send_message(const std::string& msg) {
    uint32_t len = htonl(msg.size());
    if (send(sock, &len, sizeof(len), 0) != sizeof(len)) return;
    if (send(sock, msg.data(), msg.size(), 0) != (ssize_t)msg.size()) return;
}

bool WebRTCCallee::receive_message(std::string& out) {
    uint32_t len = 0;
    ssize_t n = recv(sock, &len, sizeof(len), MSG_WAITALL);
    if (n <= 0) return false;
    len = ntohl(len);
    out.resize(len);
    return recv(sock, &out[0], len, MSG_WAITALL) == (ssize_t)len;
}

const char* WebRTCCallee::state_to_string(rtc::PeerConnection::State state) const {
    switch (state) {
        case rtc::PeerConnection::State::New: return "New";
        case rtc::PeerConnection::State::Connecting: return "Connecting";
        case rtc::PeerConnection::State::Connected: return "Connected";
        case rtc::PeerConnection::State::Disconnected: return "Disconnected";
        case rtc::PeerConnection::State::Failed: return "Failed";
        case rtc::PeerConnection::State::Closed: return "Closed";
        default: return "Unknown";
    }
}

bool WebRTCCallee::try_get_received_data(std::string& outMsg) {
    std::lock_guard<std::mutex> lock(recvMutex);
    if (recvQueue.empty()) return false;
    outMsg = std::move(recvQueue.front());
    recvQueue.pop();
    return true;
}

std::string WebRTCCallee::wait_and_get_received_data() {
    std::unique_lock<std::mutex> lock(recvMutex);
    cv.wait(lock, [this]{ return !recvQueue.empty(); });
    std::string msg = std::move(recvQueue.front());
    recvQueue.pop();
    return msg;
}

} // namespace ihrs::transport
