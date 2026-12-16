#include "ihrs/ipc/ring_info.hpp"

#include <algorithm>
#include <filesystem>
#include <stdexcept>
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
            .publisher_alive = publisher_alive()};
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
