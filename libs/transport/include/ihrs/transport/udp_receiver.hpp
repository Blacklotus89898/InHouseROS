#pragma once

#include <atomic>
#include <cstddef>
#include <functional>
#include <span>
#include <string>

#include <netinet/in.h>

namespace ihrs::transport {

/// Connectionless UDP receiver; forwards each datagram to the callback.
///
/// run() blocks on recvfrom() until stop() is called from another thread
/// (which unblocks the socket) — suitable for a dedicated receive thread.
class UdpReceiver {
public:
    /// Maximum UDP payload over IPv4 (65535 - 8 UDP - 20 IP header bytes).
    static constexpr std::size_t kMaxDatagramSize = 65507;

    /// Gets the bytes received, valid only during the call: copy what must outlive it.
    using Callback = std::function<void(std::span<const std::byte>)>;

    /// Binds to `port` on all interfaces; port 0 lets the OS pick a free one (see port()).
    /// Throws std::runtime_error on socket/bind failure.
    UdpReceiver(int port, Callback callback);

    /// Closes the socket (safe to call repeatedly).
    ~UdpReceiver();

    UdpReceiver(const UdpReceiver&) = delete;
    UdpReceiver& operator=(const UdpReceiver&) = delete;

    /// Blocking receive loop. Returns after stop() is invoked.
    void run();

    /// Unblocks run() from another thread.
    void stop();

    /// The port it is bound to: the one the OS picked when constructed with port 0.
    [[nodiscard]] int port() const { return port_; }

private:
    int sock_;
    int port_;
    sockaddr_in addr_{};
    Callback callback_;
    std::atomic<bool> running_{true};
};

} // namespace ihrs::transport
