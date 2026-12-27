#pragma once

#include <atomic>
#include <cstddef>
#include <functional>
#include <span>
#include <string>

#include <netinet/in.h>

namespace ihrs::transport {

/// Blocking TCP server for a single client connection.
///
/// run() accepts one connection, then streams every received segment to
/// the callback until the peer disconnects or stop() is called. run()
/// must be called from a dedicated thread; stop() (from any thread)
/// unblocks accept()/recv() and makes run() return promptly. Join the
/// run() thread before destroying the receiver.
class TcpReceiver {
public:
    /// Gets the bytes received, valid only during the call: copy what must outlive it.
    using Callback = std::function<void(std::span<const std::byte>)>;

    /// Binds and listens on `port` on all interfaces; port 0 lets the OS pick a free one (see
    /// port()). Throws std::runtime_error on socket/bind/listen failure.
    explicit TcpReceiver(int port, Callback callback);

    /// Closes all sockets (safe to call repeatedly).
    ~TcpReceiver();

    TcpReceiver(const TcpReceiver&) = delete;
    TcpReceiver& operator=(const TcpReceiver&) = delete;

    /// Blocking accept + receive loop. Returns after the client
    /// disconnects or stop() is invoked.
    void run();

    /// Unblocks run() from another thread.
    void stop();

    /// The port it listens on: the one the OS picked when constructed with port 0.
    [[nodiscard]] int port() const { return port_; }

private:
    /// Closes all sockets; safe to call repeatedly.
    void close();

    // Atomic: run() publishes the accepted socket while stop() may read it
    // from another thread. Sockets are only closed by the destructor (after
    // run() has returned), so stop() never shuts down a reused fd number.
    std::atomic<int> listen_sock_{-1};
    std::atomic<int> client_sock_{-1};
    int port_;
    sockaddr_in addr_{};
    Callback callback_;
    std::atomic<bool> running_{true};
};

} // namespace ihrs::transport
