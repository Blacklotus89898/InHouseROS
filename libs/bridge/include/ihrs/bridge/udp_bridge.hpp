#pragma once

#include <ihrs/core/log.hpp>
#include <ihrs/core/typed.hpp>
#include <ihrs/core/type_support.hpp>
#include <ihrs/ipc/type_tag.hpp>
#include <ihrs/transport/udp_receiver.hpp>
#include <ihrs/transport/udp_sender.hpp>

#include <atomic>
#include <cstdint>
#include <cstring>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

namespace ihrs::bridge {

namespace detail {

inline constexpr std::uint32_t kPacketMagic = 0x53524849; // "IHRS" in little-endian bytes

/// Starts every datagram, so a receiver can tell a T from anything else of its size. In the
/// sender's byte order, like the payload.
struct PacketHeader {
    std::uint32_t magic = kPacketMagic;
    std::uint32_t reserved = 0;
    std::uint64_t type_hash = 0; // tag_hash(ipc::type_tag<T>())
};
static_assert(sizeof(PacketHeader) == 16);

/// 64-bit FNV-1a.
[[nodiscard]] constexpr std::uint64_t tag_hash(std::string_view tag) noexcept {
    std::uint64_t h = 0xcbf29ce484222325ull;
    for (const char c : tag) {
        h = (h ^ static_cast<unsigned char>(c)) * 0x100000001b3ull;
    }
    return h;
}

} // namespace detail

/// Forwards messages from a typed topic to a UDP endpoint, one datagram per message: a
/// detail::PacketHeader, then the encoded payload (UDP already preserves message boundaries,
/// so no length prefix). Sends happen synchronously on the spinning thread.
template <typename T>
class UdpTopicSink final {
    static_assert(std::is_trivially_copyable_v<T>,
                  "ihrs::bridge: UDP bridge v1 supports trivially copyable payloads only");
    static_assert(sizeof(detail::PacketHeader) + sizeof(T) <=
                      transport::UDPReceiver::kMaxDatagramSize,
                  "ihrs::bridge: payload does not fit in one UDP datagram");

public:
    UdpTopicSink(core::NodeHandle node, std::string topic, const std::string& ip, int port) {
        sender_ = std::make_unique<transport::UDPSender>();
        if (!sender_->connect(ip, port)) {
            throw std::runtime_error("UdpTopicSink: cannot reach " + ip + ":" +
                                     std::to_string(port));
        }
        sub_ = node.create_subscriber<T>(topic, [this](const T& v) { send(v); });
    }

    ~UdpTopicSink() = default;

    UdpTopicSink(const UdpTopicSink&) = delete;
    UdpTopicSink& operator=(const UdpTopicSink&) = delete;

private:
    void send(const T& v) {
        const detail::PacketHeader header{.type_hash = hash_};
        encoded_.resize(sizeof(header) + core::Codec<T>::encoded_size(v));
        std::memcpy(encoded_.data(), &header, sizeof(header));
        core::Codec<T>::encode(v, encoded_.data() + sizeof(header));
        (void)sender_->send(std::span<const std::byte>(encoded_));
    }

    std::uint64_t hash_ = detail::tag_hash(ipc::type_tag<T>());
    std::unique_ptr<transport::UDPSender> sender_;
    std::shared_ptr<core::Sub<T>> sub_;
    std::vector<std::byte> encoded_;
};

/// Receives datagrams on a UDP port and republishes each decoded payload
/// onto a typed topic. Datagrams that are not a T (another type or version, or from a sender
/// before type tags) are dropped and counted; the first is reported on stderr. Owns the socket
/// and its receive thread.
template <typename T>
class UdpTopicSource final {
    static_assert(std::is_trivially_copyable_v<T>,
                  "ihrs::bridge: UDP bridge v1 supports trivially copyable payloads only");

public:
    UdpTopicSource(core::NodeHandle node, std::string topic, int port)
        : pub_(node.create_publisher<T>(topic)), topic_(std::move(topic)) {
        receiver_ = std::make_unique<transport::UDPReceiver>(
            port, [this](const std::string& chunk) { feed(chunk); });
        worker_ = std::thread([this] { receiver_->run(); });
    }

    ~UdpTopicSource() {
        if (receiver_ != nullptr) {
            receiver_->stop();
        }
        if (worker_.joinable()) {
            worker_.join();
        }
    }

    UdpTopicSource(const UdpTopicSource&) = delete;
    UdpTopicSource& operator=(const UdpTopicSource&) = delete;

    /// The port it receives on: the one the OS picked when constructed with port 0.
    [[nodiscard]] int port() const { return receiver_->port(); }

    /// Datagrams dropped as not a T.
    [[nodiscard]] std::uint64_t rejected() const noexcept {
        return rejected_.load(std::memory_order_relaxed);
    }

private:
    void feed(const std::string& datagram) {
        detail::PacketHeader header;
        if (datagram.size() == sizeof(header) + sizeof(T)) {
            std::memcpy(&header, datagram.data(), sizeof(header));
        }
        if (header.magic != detail::kPacketMagic || header.type_hash != hash_) {
            if (rejected_.fetch_add(1, std::memory_order_relaxed) == 0) {
                core::log::warn("udp bridge: %s: dropping UDP datagrams that are not %s",
                                topic_.c_str(), ipc::type_tag<T>().c_str());
            }
            return;
        }
        pub_->publish(core::Codec<T>::decode(
            reinterpret_cast<const std::byte*>(datagram.data() + sizeof(header))));
    }

    std::shared_ptr<core::Pub<T>> pub_;
    std::string topic_;
    std::uint64_t hash_ = detail::tag_hash(ipc::type_tag<T>());
    std::atomic<std::uint64_t> rejected_{0};
    std::unique_ptr<transport::UDPReceiver> receiver_;
    std::thread worker_;
};

} // namespace ihrs::bridge
