#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <optional>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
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
    /// (otherwise std::invalid_argument). `topic` is the name that tools such
    /// as `ihrs topic list` show; cut after 127 characters.
    ShmRingPublisher(std::string name, std::size_t capacity, std::string_view topic = {})
        : segment_(std::move(name), checked_size(capacity),
                   detail::ShmSegment::Mode::CreateExclusive),
          writer_(init(segment_.data(), capacity, topic)) {}

    ShmRingPublisher(const ShmRingPublisher&) = delete;
    ShmRingPublisher& operator=(const ShmRingPublisher&) = delete;

    void publish(const T& value) noexcept {
        writer_.write(value);
        detail::futex_wake_all(static_cast<detail::RingHeader*>(segment_.data())->wake);
    }

    [[nodiscard]] const std::string& name() const noexcept { return segment_.name(); }

    /// Says the publisher is still working; readers see how long ago (beat_age()). Publishing
    /// does not beat. Thread-safe, also alongside publish().
    void beat(std::chrono::steady_clock::time_point at =
                  std::chrono::steady_clock::now()) noexcept {
        static_cast<detail::RingHeader*>(segment_.data())
            ->beat.store(detail::beat_stamp(at), std::memory_order_relaxed);
    }

private:
    static std::size_t checked_size(std::size_t capacity) {
        if (!detail::valid_ring_capacity(capacity)) {
            throw std::invalid_argument("ring capacity must be a power of two >= 2, got " +
                                        std::to_string(capacity));
        }
        return detail::ring_size<T>(capacity);
    }

    static void* init(void* mem, std::size_t capacity, std::string_view topic) {
        detail::init_ring<T>(mem, capacity, topic);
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

namespace detail {

/// What ShmRingSubscriber<T> and RawRingSubscriber share. `Size` is the
/// element size, see ByteRingReader.
template <typename Size>
class RingSubscriberBase {
public:
    RingSubscriberBase(const RingSubscriberBase&) = delete;
    RingSubscriberBase& operator=(const RingSubscriberBase&) = delete;

    [[nodiscard]] bool has_new() const noexcept { return reader_.has_new(); }
    [[nodiscard]] bool publisher_alive() const noexcept { return segment_.creator_alive(); }

    /// Futex word that changes with every sample, for waiting on several
    /// things at once. Read it before has_new(). Valid as long as *this.
    [[nodiscard]] const std::atomic<std::uint32_t>& wake_word() const noexcept {
        return header().wake;
    }

    /// How long ago the publisher last beat (ShmRingPublisher::beat()); nothing if it never
    /// does, as tools and programs without an executor.
    [[nodiscard]] std::optional<std::chrono::nanoseconds> beat_age() const noexcept {
        return detail::beat_age(header().beat.load(std::memory_order_relaxed));
    }

    /// Samples lost because this subscriber was too slow.
    [[nodiscard]] std::uint64_t dropped() const noexcept { return reader_.dropped(); }
    [[nodiscard]] const std::string& name() const noexcept { return segment_.name(); }

protected:
    /// `size_of(n)` returns the Size to use for a ring with elements of n bytes. `type` is the
    /// type_tag() a typed ring must carry; empty reads any ring.
    template <typename SizeOf>
    RingSubscriberBase(std::string name, std::chrono::milliseconds timeout, SizeOf size_of,
                       Start start = Start::Next, std::string_view type = {})
        : segment_(std::move(name), sizeof(RingHeader), ShmSegment::Mode::AttachReadOnly, timeout),
          reader_(checked_reader(timeout, size_of, start, type)) {}
    ~RingSubscriberBase() = default;

    [[nodiscard]] const RingHeader& header() const noexcept {
        return *static_cast<const RingHeader*>(segment_.data());
    }

    [[nodiscard]] const ByteRingReader<Size>& reader() const noexcept { return reader_; }

    [[nodiscard]] Recv receive_bytes(std::byte* out, std::chrono::nanoseconds timeout) {
        using clock = std::chrono::steady_clock;
        const auto& wake = wake_word();
        if (const Recv r = try_receive_bytes(out); r != Recv::Empty) {
            return r;
        }
        const auto deadline = clock::now() + timeout;
        for (;;) {
            // Load the futex word before checking for data: a publish in
            // between changes the word, so the wait returns at once.
            const std::uint32_t seen = wake.load(std::memory_order_acquire);
            if (const Recv r = try_receive_bytes(out); r != Recv::Empty) {
                return r;
            }
            const auto left = deadline - clock::now();
            if (left <= clock::duration::zero()) {
                break;
            }
            futex_wait(wake, seen, left);
        }
        if (publisher_alive()) {
            return Recv::Empty;
        }
        const Recv last = try_receive_bytes(out); // published just before it went away?
        return last != Recv::Empty ? last : Recv::Disconnected;
    }

    [[nodiscard]] Recv try_receive_bytes(std::byte* out) noexcept {
        switch (reader_.try_read(out)) {
        case ReadResult::Next:
            return Recv::Got;
        case ReadResult::Skipped:
            return Recv::Overwritten;
        case ReadResult::None:
            break;
        }
        return Recv::Empty;
    }

private:
    /// A dead publisher's segment is not an error: the next one replaces it.
    [[noreturn]] void refuse(const std::string& why) const {
        const std::string what = "shared memory segment '" + name() + "' " + why;
        if (!segment_.creator_alive()) {
            throw NoPublisherError(what);
        }
        throw std::runtime_error(what);
    }

    template <typename SizeOf>
    ByteRingReader<Size> checked_reader(std::chrono::milliseconds timeout, SizeOf size_of,
                                        Start start, std::string_view type) const {
        const RingHeader& h = header();
        if (!wait_until([&h] { return h.magic.load(std::memory_order_acquire) != 0; }, timeout)) {
            throw NoPublisherError("shared memory segment '" + name() + "' is not ready");
        }
        if (h.magic.load(std::memory_order_acquire) != kRingMagic) {
            refuse("is not a ring");
        }
        if (h.version != kRingVersion) {
            refuse("is a version " + std::to_string(h.version) + " ring; this program reads " +
                   std::to_string(kRingVersion));
        }
        // Read once, through volatile: what is checked must be what is used.
        const std::size_t element_size = static_cast<const volatile std::uint32_t&>(h.element_size);
        const std::uint64_t capacity = static_cast<const volatile std::uint64_t&>(h.capacity);
        const Size size = size_of(element_size);
        if (element_size == 0 || element_size != size.bytes() || !valid_ring_capacity(capacity) ||
            (segment_.size() - sizeof(RingHeader)) / slot_stride(element_size) < capacity) {
            refuse("is not a ring of this element type");
        }
        if (!type.empty() && h.typed != 0) {
            const std::string found(h.type.data(), std::find(h.type.begin(), h.type.end(), '\0'));
            if (found != type) {
                refuse("carries " + found + "; this program reads " + std::string(type));
            }
        }
        return ByteRingReader<Size>(segment_.data(), capacity, size, start);
    }

    ShmSegment segment_;
    ByteRingReader<Size> reader_;
};

} // namespace detail

/// Reads samples from a ShmRingPublisher<T>, by default starting with the first
/// one published after construction (see Start). Maps the segment read-only.
///
/// After Disconnected, create a new subscriber to follow a restarted
/// publisher. Not thread-safe; use one subscriber per thread.
template <typename T>
class ShmRingSubscriber : public detail::RingSubscriberBase<detail::FixedSize<sizeof(T)>> {
    static_assert(std::is_trivially_copyable_v<T>,
                  "ihrs::ipc: ring payloads must be trivially copyable");
    using Size = detail::FixedSize<sizeof(T)>;

public:
    /// Throws NoPublisherError if the segment does not exist or is not ready
    /// within `attach_timeout`, and std::runtime_error if it is not a ring of
    /// elements of sizeof(T), or a ring of another type_tag<T>() (rings written by tools
    /// carry no tag and are checked by size only).
    explicit ShmRingSubscriber(
        std::string name,
        std::chrono::milliseconds attach_timeout = detail::kDefaultAttachTimeout,
        Start start = Start::Next)
        : detail::RingSubscriberBase<Size>(
              std::move(name), attach_timeout, [](std::size_t) { return Size{}; }, start,
              type_tag<T>()) {}

    /// Waits up to `timeout` for a sample; zero polls without sleeping.
    /// `out` holds a sample only after Got or Overwritten.
    [[nodiscard]] Recv receive(T& out, std::chrono::nanoseconds timeout) {
        return this->receive_bytes(reinterpret_cast<std::byte*>(&out), timeout);
    }

    /// Takes a sample if there is one: Got, Overwritten or Empty. Makes no
    /// system call, so it does not notice a dead publisher.
    [[nodiscard]] Recv try_receive(T& out) noexcept {
        return this->try_receive_bytes(reinterpret_cast<std::byte*>(&out));
    }
};

} // namespace ihrs::ipc
