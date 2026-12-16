#pragma once

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>

#include "ihrs/ipc/detail/futex.hpp"
#include "ihrs/ipc/detail/seqlock_ring.hpp"
#include "ihrs/ipc/detail/shm_segment.hpp"

namespace ihrs::ipc {

/// Publishes samples into a shared-memory ring that any number of
/// ShmRingSubscriber<T> can read.
///
/// publish() never waits for readers: when the ring is full the oldest sample
/// is overwritten. One publisher per segment; a second one throws
/// std::runtime_error. A segment left behind by a dead publisher is replaced.
/// publish() is not thread-safe.
template <typename T>
class ShmRingPublisher {
public:
    /// `capacity` is the number of samples kept: a power of two, at least 2
    /// (otherwise std::invalid_argument).
    ShmRingPublisher(std::string name, std::size_t capacity)
        : segment_(std::move(name), checked_size(capacity),
                   detail::ShmSegment::Mode::CreateExclusive),
          writer_(init(segment_.data(), capacity)) {}

    ShmRingPublisher(const ShmRingPublisher&) = delete;
    ShmRingPublisher& operator=(const ShmRingPublisher&) = delete;

    void publish(const T& value) noexcept {
        writer_.write(value);
        detail::futex_wake_all(static_cast<detail::RingHeader*>(segment_.data())->wake);
    }

    [[nodiscard]] const std::string& name() const noexcept { return segment_.name(); }

private:
    static std::size_t checked_size(std::size_t capacity) {
        if (!detail::valid_ring_capacity(capacity)) {
            throw std::invalid_argument("ring capacity must be a power of two >= 2, got " +
                                        std::to_string(capacity));
        }
        return detail::ring_size<T>(capacity);
    }

    static void* init(void* mem, std::size_t capacity) {
        detail::init_ring<T>(mem, capacity);
        return mem;
    }

    detail::ShmSegment segment_;
    detail::RingWriter<T> writer_;
};

enum class Recv {
    Got,          // the next sample, in order
    Overwritten,  // the newest sample; older ones were lost (see dropped())
    Empty,        // timeout, nothing new
    Disconnected, // timeout, and the publisher is gone
};

/// Reads samples from a ShmRingPublisher<T>, starting with the first one
/// published after construction. Maps the segment read-only.
///
/// After Disconnected, create a new subscriber to follow a restarted
/// publisher. Not thread-safe; use one subscriber per thread.
template <typename T>
class ShmRingSubscriber {
public:
    /// Throws std::runtime_error if the segment does not exist, is not ready
    /// within `attach_timeout`, or is not a ring of elements of sizeof(T).
    explicit ShmRingSubscriber(
        std::string name,
        std::chrono::milliseconds attach_timeout = detail::kDefaultAttachTimeout)
        : segment_(std::move(name), sizeof(detail::RingHeader),
                   detail::ShmSegment::Mode::AttachReadOnly, attach_timeout),
          reader_(checked(segment_, attach_timeout)) {}

    ShmRingSubscriber(const ShmRingSubscriber&) = delete;
    ShmRingSubscriber& operator=(const ShmRingSubscriber&) = delete;

    /// Waits up to `timeout` for a sample; zero polls without sleeping.
    /// `out` holds a sample only after Got or Overwritten.
    [[nodiscard]] Recv receive(T& out, std::chrono::nanoseconds timeout) {
        using clock = std::chrono::steady_clock;
        const auto& wake = wake_word();
        if (const Recv r = try_receive(out); r != Recv::Empty) {
            return r;
        }
        const auto deadline = clock::now() + timeout;
        for (;;) {
            // Load the futex word before checking for data: a publish in
            // between changes the word, so the wait returns at once.
            const std::uint32_t seen = wake.load(std::memory_order_acquire);
            if (const Recv r = try_receive(out); r != Recv::Empty) {
                return r;
            }
            const auto left = deadline - clock::now();
            if (left <= clock::duration::zero()) {
                break;
            }
            detail::futex_wait(wake, seen, left);
        }
        if (publisher_alive()) {
            return Recv::Empty;
        }
        const Recv last = try_receive(out); // published just before it went away?
        return last != Recv::Empty ? last : Recv::Disconnected;
    }

    /// Takes a sample if there is one: Got, Overwritten or Empty. Makes no
    /// system call, so it does not notice a dead publisher.
    [[nodiscard]] Recv try_receive(T& out) noexcept {
        switch (reader_.try_read(out)) {
        case detail::ReadResult::Next:
            return Recv::Got;
        case detail::ReadResult::Skipped:
            return Recv::Overwritten;
        case detail::ReadResult::None:
            break;
        }
        return Recv::Empty;
    }

    [[nodiscard]] bool has_new() const noexcept { return reader_.has_new(); }
    [[nodiscard]] bool publisher_alive() const noexcept { return segment_.creator_alive(); }

    /// Futex word that changes with every sample, for waiting on several
    /// things at once. Read it before has_new(). Valid as long as *this.
    [[nodiscard]] const std::atomic<std::uint32_t>& wake_word() const noexcept {
        return static_cast<const detail::RingHeader*>(segment_.data())->wake;
    }

    /// Samples lost because this subscriber was too slow.
    [[nodiscard]] std::uint64_t dropped() const noexcept { return reader_.dropped(); }
    [[nodiscard]] const std::string& name() const noexcept { return segment_.name(); }

private:
    static const void* checked(const detail::ShmSegment& segment,
                               std::chrono::milliseconds timeout) {
        const auto* header = static_cast<const detail::RingHeader*>(segment.data());
        if (!detail::wait_until(
                [header] { return header->initialized.load(std::memory_order_acquire); },
                timeout)) {
            throw std::runtime_error("shared memory segment '" + segment.name() +
                                     "' is not an initialized ring");
        }
        if (header->magic != detail::kRingMagic || header->version != detail::kRingVersion ||
            header->element_size != sizeof(T) || !detail::valid_ring_capacity(header->capacity) ||
            (segment.size() - sizeof(detail::RingHeader)) / sizeof(detail::RingSlot<T>) <
                header->capacity) {
            throw std::runtime_error("shared memory segment '" + segment.name() +
                                     "' is not a ring of this element type");
        }
        return segment.data();
    }

    detail::ShmSegment segment_;
    detail::RingReader<T> reader_;
};

} // namespace ihrs::ipc
