#include "ihrs/transport/tcp_sender.hpp"

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include "ihrs/transport/framing.hpp"

namespace ihrs::transport {

TCPSender::~TCPSender() {
    close();
}

bool TCPSender::connect(const std::string& ip, int port) {
    close(); // reconnecting must not leak the previous socket
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(static_cast<uint16_t>(port));
    if (inet_pton(AF_INET, ip.c_str(), &addr.sin_addr) != 1) {
        last_error_ = EINVAL;
        return false;
    }

    sock_ = socket(AF_INET, SOCK_STREAM, 0);
    if (sock_ < 0) {
        last_error_ = errno;
        return false;
    }
    if (::connect(sock_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
        const int err = errno;
        close();
        last_error_ = err;
        return false;
    }
    return true;
}

bool TCPSender::send(std::span<const std::byte> data) {
    if (sock_ < 0) {
        return false;
    }
    // A stream send may write only part of the buffer: loop until all bytes
    // are out, otherwise the peer's framing desynchronizes. MSG_NOSIGNAL
    // turns "peer closed" into EPIPE instead of a process-killing SIGPIPE.
    std::size_t sent = 0;
    while (sent < data.size()) {
        const ssize_t rc = ::send(sock_, data.data() + sent, data.size() - sent, MSG_NOSIGNAL);
        if (rc < 0) {
            if (errno == EINTR) {
                continue;
            }
            last_error_ = errno;
            return false;
        }
        sent += static_cast<std::size_t>(rc);
    }
    return true;
}

bool TCPSender::send_framed(std::span<const std::byte> data) {
    frame_scratch_.clear();
    framing::write_frame(frame_scratch_, data);
    return send(std::span<const std::byte>(frame_scratch_));
}

void TCPSender::close() {
    if (sock_ >= 0) {
        ::close(sock_);
        sock_ = -1;
    }
    last_error_ = 0;
}

} // namespace ihrs::transport
