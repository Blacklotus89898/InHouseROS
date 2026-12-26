#include "ihrs/transport/udp_receiver.hpp"

#include <sys/socket.h>
#include <unistd.h>

#include <cstring>
#include <ihrs/core/log.hpp>
#include <stdexcept>
#include <vector>

namespace ihrs::transport {

UDPReceiver::UDPReceiver(int port, Callback callback)
    : sock_(-1), port_(port), callback_(std::move(callback)) {
    sock_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock_ < 0) {
        throw std::runtime_error("UDP socket creation failed");
    }

    std::memset(&addr_, 0, sizeof(addr_));
    addr_.sin_family = AF_INET;
    addr_.sin_addr.s_addr = INADDR_ANY;
    addr_.sin_port = htons(static_cast<uint16_t>(port_));

    if (bind(sock_, reinterpret_cast<sockaddr*>(&addr_), sizeof(addr_)) < 0) {
        ::close(sock_);
        sock_ = -1;
        throw std::runtime_error("UDP bind failed");
    }

    socklen_t len = sizeof(addr_);
    if (getsockname(sock_, reinterpret_cast<sockaddr*>(&addr_), &len) < 0) {
        ::close(sock_);
        sock_ = -1;
        throw std::runtime_error("UDP getsockname failed");
    }
    port_ = ntohs(addr_.sin_port); // the port the OS chose, when asked for 0
}

UDPReceiver::~UDPReceiver() {
    stop();
    if (sock_ >= 0) {
        ::close(sock_);
        sock_ = -1;
    }
}

void UDPReceiver::run() {
    // Largest possible UDP payload: anything smaller silently truncates.
    std::vector<char> buffer(kMaxDatagramSize);
    sockaddr_in sender_addr{};

    core::log::debug("udp receiver: listening on port %u", static_cast<unsigned>(port_));
    while (running_.load(std::memory_order_relaxed)) {
        socklen_t sender_len = sizeof(sender_addr);
        const ssize_t n = recvfrom(sock_, buffer.data(), buffer.size(), 0,
                                   reinterpret_cast<sockaddr*>(&sender_addr), &sender_len);
        if (n <= 0) {
            if (!running_.load(std::memory_order_relaxed)) {
                break; // stop() shut the socket down
            }
            continue;
        }
        callback_(std::string(buffer.data(), static_cast<std::size_t>(n))); // binary-safe
    }
}

void UDPReceiver::stop() {
    running_.store(false, std::memory_order_relaxed);
    if (sock_ >= 0) {
        ::shutdown(sock_, SHUT_RDWR);
    }
}

} // namespace ihrs::transport
