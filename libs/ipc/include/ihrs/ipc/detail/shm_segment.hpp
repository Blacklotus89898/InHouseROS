#pragma once

#include <atomic>
#include <chrono>
#include <cstddef>
#include <functional>
#include <string>

namespace ihrs::ipc::detail {

/// Default time an endpoint waits for a peer to size/initialize a segment.
inline constexpr std::chrono::milliseconds kDefaultAttachTimeout{2000};

// Flags living in shared memory must not need a lock (or per-process state).
static_assert(std::atomic<bool>::is_always_lock_free,
              "ihrs::ipc requires lock-free std::atomic<bool> for shared memory flags");

/// RAII owner of one mapped POSIX shared-memory segment.
///
/// - CreateOrAttach: the first caller creates and sizes the segment and
///   becomes its owner (unlinks it on destruction); later callers attach.
/// - Attach: the segment must already exist.
///
/// `size` is the size a creator gives the segment. Attaching waits (up to
/// `timeout`) until the segment is at least `min_attach_size` bytes (default:
/// `size`), so a reader never maps a file the creator has not sized yet
/// (touching it would raise SIGBUS), then maps the creator's actual size. Throws std::invalid_argument for a
/// zero size and std::runtime_error on any system-call failure or timeout.
///
/// Security: segments are created owner-only (0600), and attaching to a
/// segment owned by another user is refused (it could hold a hostile mutex).
class ShmSegment {
public:
    enum class Mode { CreateOrAttach, Attach };

    ShmSegment(std::string name, std::size_t size, Mode mode,
               std::chrono::milliseconds timeout = kDefaultAttachTimeout,
               std::size_t min_attach_size = 0);
    ~ShmSegment();

    ShmSegment(const ShmSegment&) = delete;
    ShmSegment& operator=(const ShmSegment&) = delete;
    ShmSegment(ShmSegment&&) = delete;
    ShmSegment& operator=(ShmSegment&&) = delete;

    [[nodiscard]] void* data() const noexcept { return ptr_; }
    [[nodiscard]] std::size_t size() const noexcept { return size_; }
    [[nodiscard]] bool is_creator() const noexcept { return is_creator_; }
    [[nodiscard]] const std::string& name() const noexcept { return name_; }

private:
    void release() noexcept;

    std::string name_;
    std::size_t size_;
    void* ptr_ = nullptr;
    int fd_ = -1;
    bool is_creator_ = false;
};

/// Polls `ready` until it returns true or `timeout` elapses.
/// Returns whether it became ready.
bool wait_until(const std::function<bool()>& ready, std::chrono::milliseconds timeout);

} // namespace ihrs::ipc::detail
