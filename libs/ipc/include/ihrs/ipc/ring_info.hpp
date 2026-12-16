#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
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

/// Describes one segment; nothing if it is missing, not a ring, or not readable.
[[nodiscard]] std::optional<RingInfo> inspect_ring(const std::string& segment);

/// Every ring of this user on this machine, sorted by topic, then segment.
/// Includes rings left behind by a dead publisher.
[[nodiscard]] std::vector<RingInfo> list_rings();

} // namespace ihrs::ipc
