#include "ihrs/transport/tcp_receiver.hpp"

#include <sys/socket.h>
#include <unistd.h>

#include <cstring>
#include <ihrs/core/log.hpp>
#include <stdexcept>
#include <vector>

namespace ihrs::transport {

TCPReceiver::TCPReceiver(int port, Callback callback)
    : port_(port), callback_(std::move(callback)) {
    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        throw std::runtime_error("TCP socket creation failed");
    }
    listen_sock_ = fd;

    std::memset(&addr_, 0, sizeof(addr_));
    addr_.sin_family = AF_INET;
    addr_.sin_addr.s_addr = INADDR_ANY;
    addr_.sin_port = htons(static_cast<uint16_t>(port_));

    if (::bind(fd, reinterpret_cast<sockaddr*>(&addr_), sizeof(addr_)) < 0) {
        close();
        throw std::runtime_error("TCP bind failed");
    }

    if (::listen(fd, 1) < 0) {
        close();
        throw std::runtime_error("TCP listen failed");
    }

    socklen_t len = sizeof(addr_);
    if (::getsockname(fd, reinterpret_cast<sockaddr*>(&addr_), &len) < 0) {
        close();
        throw std::runtime_error("TCP getsockname failed");
    }
    port_ = ntohs(addr_.sin_port); // the port the OS chose, when asked for 0
}

TCPReceiver::~TCPReceiver() {
    stop();
    close();
}

void TCPReceiver::run() {
    core::log::debug("tcp receiver: waiting for a connection on port %u",
                     static_cast<unsigned>(port_));

    sockaddr_in client_addr{};
    socklen_t client_len = sizeof(client_addr);

    const int client = ::accept(listen_sock_.load(), reinterpret_cast<sockaddr*>(&client_addr), &client_len);
    if (client < 0) {
        if (running_.load(std::memory_order_relaxed)) {
            core::log::error("tcp receiver: accept failed on port %u",
                             static_cast<unsigned>(port_));
        }
        return; // stop() closed the socket
    }

    client_sock_ = client;
    if (!running_.load()) {
        ::shutdown(client, SHUT_RDWR); // stop() raced with accept()
    }
    core::log::info("tcp receiver: client connected on port %u", static_cast<unsigned>(port_));

    std::vector<char> buffer(64 * 1024);
    while (running_.load(std::memory_order_relaxed)) {
        const ssize_t n = recv(client, buffer.data(), buffer.size(), 0);
        if (n <= 0) {
            break; // peer closed or stop() shut the socket down
        }
        callback_(std::string(buffer.data(), static_cast<std::size_t>(n))); // binary-safe
    }

    core::log::info("tcp receiver: client disconnected from port %u", static_cast<unsigned>(port_));
}

void TCPReceiver::stop() {
    running_.store(false);
    if (const int fd = listen_sock_.load(); fd >= 0) {
        ::shutdown(fd, SHUT_RDWR);
    }
    if (const int fd = client_sock_.load(); fd >= 0) {
        ::shutdown(fd, SHUT_RDWR);
    }
}

void TCPReceiver::close() {
    if (const int fd = client_sock_.exchange(-1); fd >= 0) {
        ::close(fd);
    }
    if (const int fd = listen_sock_.exchange(-1); fd >= 0) {
        ::close(fd);
    }
}

} // namespace ihrs::transport
