#include "ihrs/ipc/ring_info.hpp"

#include <algorithm>
#include <filesystem>
#include <limits>
#include <span>
#include <stdexcept>
#include <string>
#include <system_error>
#include <tuple>
#include <utility>

namespace ihrs::ipc {

namespace {

/// Does not rely on the writer having terminated the text.
template <std::size_t N>
std::string text(const std::array<char, N>& chars) {
    return {chars.begin(), std::find(chars.begin(), chars.end(), '\0')};
}

} // namespace

RawRingSubscriber::RawRingSubscriber(std::string segment, std::chrono::milliseconds attach_timeout,
                                     Start start)
    : RingSubscriberBase(
          std::move(segment), attach_timeout,
          [](std::size_t element_size) { return detail::RuntimeSize{element_size}; }, start) {}

Recv RawRingSubscriber::receive(std::vector<std::byte>& out, std::chrono::nanoseconds timeout) {
    out.resize(reader().element_size());
    return receive_bytes(out.data(), timeout);
}

RingInfo RawRingSubscriber::info() const {
    const detail::RingHeader& h = header();
    return {.segment = name(),
            .topic = text(h.topic),
            .type = text(h.type),
            .element_size = reader().element_size(),
            .capacity = reader().capacity(),
            .published = h.published.load(std::memory_order_acquire),
            .publisher_alive = publisher_alive(),
            .beat_age = beat_age()};
}

namespace {

std::size_t checked_ring_size(std::size_t capacity, std::size_t element_size) {
    if (!detail::valid_ring_capacity(capacity)) {
        throw std::invalid_argument("ring capacity must be a power of two >= 2, got " +
                                    std::to_string(capacity));
    }
    constexpr std::size_t kMaxElement = std::size_t{1} << 30; // the header stores 32 bits
    if (element_size == 0 || element_size > kMaxElement) {
        throw std::invalid_argument("ring element size must be 1 to 2^30 bytes, got " +
                                    std::to_string(element_size));
    }
    const std::size_t stride = detail::slot_stride(element_size);
    constexpr std::size_t kMaxBytes = std::numeric_limits<std::size_t>::max();
    if (capacity > (kMaxBytes - sizeof(detail::RingHeader)) / stride) {
        throw std::invalid_argument("ring of " + std::to_string(capacity) + " samples of " +
                                    std::to_string(element_size) + " bytes is too large");
    }
    return sizeof(detail::RingHeader) + capacity * stride;
}

} // namespace

RawRingPublisher::RawRingPublisher(std::string segment, std::size_t capacity,
                                   std::size_t element_size, std::string_view topic,
                                   std::string_view type)
    : writer_size_(element_size),
      segment_(std::move(segment), checked_ring_size(capacity, element_size),
               detail::ShmSegment::Mode::CreateExclusive),
      writer_((detail::init_byte_ring(segment_.data(), capacity, element_size, topic, type),
               segment_.data()),
              detail::RuntimeSize{element_size}) {}

void RawRingPublisher::publish(std::span<const std::byte> sample) {
    if (sample.size() != writer_size_) {
        throw std::invalid_argument("a sample of " + std::to_string(sample.size()) +
                                    " bytes for a ring of " + std::to_string(writer_size_) +
                                    "-byte samples");
    }
    writer_.write(sample.data());
    detail::futex_wake_all(static_cast<detail::RingHeader*>(segment_.data())->wake);
}

std::optional<RingInfo> inspect_ring(const std::string& segment) {
    try {
        return RawRingSubscriber(segment, std::chrono::milliseconds(0)).info();
    } catch (const std::runtime_error&) {
        return std::nullopt;
    }
}

std::vector<RingInfo> list_rings() {
    namespace fs = std::filesystem;
    std::vector<RingInfo> rings;
    std::error_code error;
    // Where Linux keeps POSIX shared memory (see shm_overview(7)).
    for (fs::directory_iterator it("/dev/shm", error), end; !error && it != end;
         it.increment(error)) {
        std::error_code gone; // the entry may vanish while we look at it
        if (!fs::is_regular_file(it->symlink_status(gone))) {
            continue;
        }
        if (auto info = inspect_ring("/" + it->path().filename().string())) {
            rings.push_back(std::move(*info));
        }
    }
    std::sort(rings.begin(), rings.end(), [](const RingInfo& a, const RingInfo& b) {
        return std::tie(a.topic, a.segment) < std::tie(b.topic, b.segment);
    });
    return rings;
}

} // namespace ihrs::ipc
