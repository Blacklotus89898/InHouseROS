#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "ihrs/ipc/shm_ring.hpp"

/// Finding and reading rings without knowing their element type, for tools.
namespace ihrs::ipc {

struct RingInfo {
    std::string segment;
    std::string topic; // empty if the publisher gave none
    std::string type;  // as the publisher's compiler spells it
    std::size_t element_size = 0;
    std::size_t capacity = 0;
    std::uint64_t published = 0; // samples so far
    bool publisher_alive = false;
    std::optional<std::chrono::nanoseconds> beat_age; // since its last beat; none: never beats
};

/// Reads samples of any type as bytes. Otherwise like ShmRingSubscriber<T>.
class RawRingSubscriber : public detail::RingSubscriberBase<detail::RuntimeSize> {
public:
    /// Throws std::runtime_error if the segment does not exist, is not ready
    /// within `attach_timeout`, or is not a ring.
    explicit RawRingSubscriber(
        std::string segment,
        std::chrono::milliseconds attach_timeout = detail::kDefaultAttachTimeout,
        Start start = Start::Next);

    /// Resizes `out` to the element size.
    [[nodiscard]] Recv receive(std::vector<std::byte>& out, std::chrono::nanoseconds timeout);

    /// The ring as it is now.
    [[nodiscard]] RingInfo info() const;
};

/// Publishes samples given as bytes, for tools. Otherwise like ShmRingPublisher<T>:
/// one publisher per segment (a second one throws std::runtime_error), and a
/// segment left behind by a dead publisher is replaced.
class RawRingPublisher {
public:
    /// `capacity` is a power of two, at least 2, and `element_size` above 0
    /// (otherwise std::invalid_argument). `topic` and `type` are what tools show.
    RawRingPublisher(std::string segment, std::size_t capacity, std::size_t element_size,
                     std::string_view topic = {}, std::string_view type = {});

    /// `sample` must be element_size() bytes (otherwise std::invalid_argument).
    void publish(std::span<const std::byte> sample);

    [[nodiscard]] std::size_t element_size() const noexcept { return writer_size_; }
    [[nodiscard]] const std::string& name() const noexcept { return segment_.name(); }

private:
    std::size_t writer_size_;
    detail::ShmSegment segment_;
    detail::ByteRingWriter<detail::RuntimeSize> writer_;
};

/// Describes one segment; nothing if it is missing, not a ring, or not readable.
[[nodiscard]] std::optional<RingInfo> inspect_ring(const std::string& segment);

/// Every ring of this user on this machine, sorted by topic, then segment.
/// Includes rings left behind by a dead publisher.
[[nodiscard]] std::vector<RingInfo> list_rings();

} // namespace ihrs::ipc
