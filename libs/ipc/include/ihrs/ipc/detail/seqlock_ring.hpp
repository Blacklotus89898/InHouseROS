#pragma once

#include "ihrs/ipc/type_tag.hpp"

#include <array>
#include <atomic>
#include <bit>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>

/// Lock-free single-writer, many-reader ring buffer over raw memory.
///
/// The writer never waits: it overwrites the oldest slot. Readers never write
/// to the ring; each keeps its own position and detects overwritten slots.
/// Protocol and correctness argument: docs/design/shm-ring-buffer.md.
namespace ihrs::ipc {

/// The first sample a new subscriber gets.
enum class Start {
    Next,   // the first one published after it attached
    Latest, // the newest one already there, if any: for maps, goals, settings
};

} // namespace ihrs::ipc

namespace ihrs::ipc::detail {

inline constexpr std::size_t kCacheLine = 64;
inline constexpr std::uint64_t kRingMagic = 0x474E495253524849ull; // "IHRSRING"
inline constexpr std::uint32_t kRingVersion = 2;
/// Longer names are cut. They are for people and tools, not for matching.
inline constexpr std::size_t kMaxTopicName = 127;
inline constexpr std::size_t kMaxTypeName = 127;

struct alignas(kCacheLine) RingHeader {
    /// kRingMagic once the ring is ready; written last.
    std::atomic<std::uint64_t> magic{0};
    std::uint32_t version = kRingVersion;
    std::uint32_t element_size = 0;
    std::uint64_t capacity = 0; // power of two, >= 2
    /// 1: `type` is the writer's type_tag(), which typed readers check. 0: it is for people
    /// only (rings written by tools, or by builds before type tags), and readers check the size.
    /// In bytes the first cache line had spare, so older readers ignore it.
    std::uint32_t typed = 0;
    /// steady_clock nanoseconds (CLOCK_MONOTONIC: the same in every process) of the publisher's
    /// last heartbeat; 0 if it never beats. Also in spare bytes of the first cache line.
    std::atomic<std::uint64_t> beat{0};

    /// Samples published so far; sample n lives in slot (n - 1) % capacity.
    alignas(kCacheLine) std::atomic<std::uint64_t> published{0};
    /// Low 32 bits of `published`: futex words are 32-bit.
    std::atomic<std::uint32_t> wake{0};

    /// Null-terminated. They never change once `magic` is set.
    alignas(kCacheLine) std::array<char, kMaxTopicName + 1> topic{};
    std::array<char, kMaxTypeName + 1> type{};
};
// Fields added since version 2 (typed, beat) fit in the first line: older readers find the
// rest where they expect it.
static_assert(offsetof(RingHeader, published) == kCacheLine);

using ipc::type_name;

/// A beat time as stored in RingHeader::beat.
[[nodiscard]] inline std::uint64_t beat_stamp(std::chrono::steady_clock::time_point at) noexcept {
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(at.time_since_epoch());
    return ns.count() > 0 ? static_cast<std::uint64_t>(ns.count()) : 1; // 0: never beat
}

/// How long ago `stamp` was; nothing if it is 0 (never beat).
[[nodiscard]] inline std::optional<std::chrono::nanoseconds>
beat_age(std::uint64_t stamp) noexcept {
    if (stamp == 0) {
        return std::nullopt;
    }
    const std::uint64_t now = beat_stamp(std::chrono::steady_clock::now());
    return std::chrono::nanoseconds(now > stamp ? static_cast<std::int64_t>(now - stamp) : 0);
}

/// seq == 2n: holds sample n. Odd: the writer is inside the slot.
template <typename T>
struct alignas(kCacheLine) RingSlot {
    static constexpr std::size_t kWords = (sizeof(T) + 7) / 8;

    std::atomic<std::uint64_t> seq{0};
    // Atomic words: readers may copy a slot while the writer changes it, which
    // would be a data race (undefined behaviour) on a plain T.
    std::array<std::atomic<std::uint64_t>, kWords> words{};
};

static_assert(std::atomic<std::uint64_t>::is_always_lock_free &&
                  std::atomic<std::uint32_t>::is_always_lock_free,
              "ihrs::ipc: the ring needs lock-free atomics in shared memory");

[[nodiscard]] constexpr bool valid_ring_capacity(std::uint64_t capacity) noexcept {
    return capacity >= 2 && std::has_single_bit(capacity);
}

template <typename T>
[[nodiscard]] constexpr std::size_t ring_size(std::size_t capacity) noexcept {
    return sizeof(RingHeader) + capacity * sizeof(RingSlot<T>);
}

/// sizeof(RingSlot<T>) for a T of `element_size` bytes.
[[nodiscard]] constexpr std::size_t slot_stride(std::size_t element_size) noexcept {
    const std::size_t used = 8 + (element_size + 7) / 8 * 8;
    return (used + kCacheLine - 1) / kCacheLine * kCacheLine;
}

/// Builds an empty ring of `element_size`-byte samples in `mem`
/// (sizeof(RingHeader) + capacity * slot_stride(element_size) bytes, cache-line
/// aligned) and then sets `magic`. `type` is checked by typed readers if `typed`, otherwise it
/// is shown by tools only.
inline void init_byte_ring(void* mem, std::size_t capacity, std::size_t element_size,
                           std::string_view topic, std::string_view type, bool typed = false) {
    auto* header = std::construct_at(static_cast<RingHeader*>(mem));
    header->typed = typed ? 1 : 0;
    header->element_size = static_cast<std::uint32_t>(element_size);
    header->capacity = capacity;
    topic.copy(header->topic.data(), kMaxTopicName);
    type.copy(header->type.data(), kMaxTypeName);
    auto* slots = static_cast<std::byte*>(mem) + sizeof(RingHeader);
    const std::size_t words = slot_stride(element_size) / 8;
    for (std::size_t i = 0; i < capacity * words; ++i) {
        std::construct_at(reinterpret_cast<std::atomic<std::uint64_t>*>(slots) + i, 0);
    }
    header->magic.store(kRingMagic, std::memory_order_release);
}

/// init_byte_ring() for samples of type T.
template <typename T>
void init_ring(void* mem, std::size_t capacity, std::string_view topic = {}) {
    static_assert(sizeof(RingSlot<T>) == slot_stride(sizeof(T)));
    init_byte_ring(mem, capacity, sizeof(T), topic, type_tag<T>(), true);
}

/// Bytes of the element that word `i` of its slot holds.
[[nodiscard]] constexpr std::size_t word_bytes(std::size_t element_size, std::size_t i) noexcept {
    const std::size_t left = element_size - i * 8;
    return left < 8 ? left : 8;
}

enum class ReadResult {
    None,    // nothing new; `out` is unspecified
    Next,    // the sample after the previous one
    Skipped, // the newest sample; older ones were overwritten
};

/// Element size known at compile time.
template <std::size_t N>
struct FixedSize {
    [[nodiscard]] static constexpr std::size_t bytes() noexcept { return N; }
};

/// Element size read from the ring's header.
struct RuntimeSize {
    std::size_t n;
    [[nodiscard]] std::size_t bytes() const noexcept { return n; }
};

/// The only writer of a ring. Not thread-safe.
template <typename Size>
class ByteRingWriter {
public:
    /// `size` must be the element size the ring was built with.
    ByteRingWriter(void* mem, Size size) noexcept
        : size_(size),
          header_(static_cast<RingHeader*>(mem)),
          slots_(static_cast<std::byte*>(mem) + sizeof(RingHeader)),
          mask_(header_->capacity - 1),
          count_(header_->published.load(std::memory_order_relaxed)) {}

    /// `value` holds one element.
    void write(const std::byte* value) noexcept {
        const std::uint64_t n = ++count_;
        // A RingSlot: its sequence number, then the words of the element.
        auto* slot = reinterpret_cast<std::atomic<std::uint64_t>*>(
            slots_ + ((n - 1) & mask_) * slot_stride(size_.bytes()));

        // Mark the slot busy. The release stores below carry this mark along:
        // a reader that sees any new word also sees the odd number.
        slot->store(2 * n - 1, std::memory_order_relaxed);
        for (std::size_t i = 0; i * 8 < size_.bytes(); ++i) {
            std::uint64_t word = 0;
            std::memcpy(&word, value + i * 8, word_bytes(size_.bytes(), i));
            slot[1 + i].store(word, std::memory_order_release);
        }
        slot->store(2 * n, std::memory_order_release);
        header_->published.store(n, std::memory_order_release);
        header_->wake.store(static_cast<std::uint32_t>(n), std::memory_order_release);
    }

private:
    [[no_unique_address]] Size size_;
    RingHeader* header_;
    std::byte* slots_;
    std::uint64_t mask_;
    std::uint64_t count_;
};

/// ByteRingWriter for elements of type T.
template <typename T>
class RingWriter : public ByteRingWriter<FixedSize<sizeof(T)>> {
    static_assert(std::is_trivially_copyable_v<T>,
                  "ihrs::ipc: ring payloads must be trivially copyable");
    using Base = ByteRingWriter<FixedSize<sizeof(T)>>;

public:
    explicit RingWriter(void* mem) noexcept : Base(mem, {}) {}

    void write(const T& value) noexcept {
        Base::write(reinterpret_cast<const std::byte*>(&value));
    }
};

/// One reader's view of a ring.
/// Not thread-safe; use one reader per thread.
template <typename Size>
class ByteRingReader {
public:
    /// `capacity` and `size` are the caller's checked copies: the header is
    /// shared memory and may change, so the reader never reads them from there.
    ByteRingReader(const void* mem, std::uint64_t capacity, Size size,
                   Start start = Start::Next) noexcept
        : size_(size),
          header_(static_cast<const RingHeader*>(mem)),
          slots_(static_cast<const std::byte*>(mem) + sizeof(RingHeader)),
          mask_(capacity - 1),
          next_(header_->published.load(std::memory_order_acquire) + 1) {
        if (start == Start::Latest && next_ > 1) {
            --next_;
        }
    }

    /// `out` has room for one element.
    [[nodiscard]] ReadResult try_read(std::byte* out) noexcept {
        // Bounded: a writer that keeps lapping us must not trap the caller.
        for (int attempt = 0; attempt < kMaxAttempts; ++attempt) {
            const std::uint64_t newest = header_->published.load(std::memory_order_acquire);
            if (newest < next_) {
                return ReadResult::None;
            }
            if (attempt > 0 && newest > next_) {
                skip_to(newest);
            }
            if (copy(next_, out)) {
                ++next_;
                const bool skipped = skipped_;
                skipped_ = false;
                return skipped ? ReadResult::Skipped : ReadResult::Next;
            }
        }
        return ReadResult::None;
    }

    /// Whether a sample this reader has not seen was published.
    [[nodiscard]] bool has_new() const noexcept {
        return header_->published.load(std::memory_order_acquire) >= next_;
    }

    [[nodiscard]] std::size_t element_size() const noexcept { return size_.bytes(); }
    [[nodiscard]] std::uint64_t capacity() const noexcept { return mask_ + 1; }

    /// Samples overwritten before this reader got to them.
    [[nodiscard]] std::uint64_t dropped() const noexcept { return dropped_; }

private:
    static constexpr int kMaxAttempts = 16;

    void skip_to(std::uint64_t n) noexcept {
        dropped_ += n - next_;
        next_ = n;
        skipped_ = true;
    }

    /// Copies sample n; false if the slot no longer held it throughout.
    [[nodiscard]] bool copy(std::uint64_t n, std::byte* out) const noexcept {
        // A RingSlot: its sequence number, then the words of the element.
        const auto* slot = reinterpret_cast<const std::atomic<std::uint64_t>*>(
            slots_ + ((n - 1) & mask_) * slot_stride(size_.bytes()));
        if (slot->load(std::memory_order_acquire) != 2 * n) {
            return false;
        }
        for (std::size_t i = 0; i * 8 < size_.bytes(); ++i) {
            const std::uint64_t word = slot[1 + i].load(std::memory_order_acquire);
            std::memcpy(out + i * 8, &word, word_bytes(size_.bytes(), i));
        }
        return slot->load(std::memory_order_relaxed) == 2 * n;
    }

    [[no_unique_address]] Size size_;
    const RingHeader* header_;
    const std::byte* slots_;
    std::uint64_t mask_;
    std::uint64_t next_;
    std::uint64_t dropped_ = 0;
    bool skipped_ = false;
};

/// ByteRingReader for elements of type T.
template <typename T>
class RingReader : public ByteRingReader<FixedSize<sizeof(T)>> {
    static_assert(std::is_trivially_copyable_v<T>,
                  "ihrs::ipc: ring payloads must be trivially copyable");
    using Base = ByteRingReader<FixedSize<sizeof(T)>>;

public:
    explicit RingReader(const void* mem, Start start = Start::Next) noexcept
        : Base(mem, static_cast<const RingHeader*>(mem)->capacity, {}, start) {}

    [[nodiscard]] ReadResult try_read(T& out) noexcept {
        return Base::try_read(reinterpret_cast<std::byte*>(&out));
    }
};

} // namespace ihrs::ipc::detail
