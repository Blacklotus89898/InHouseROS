#pragma once

#include <chrono>
#include <cstddef>
#include <functional>
#include <stdexcept>
#include <string>

namespace ihrs::ipc {

/// There is no publisher to attach to: none has started, it is not ready yet, or
/// it died. Trying again later may work.
class NoPublisherError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

} // namespace ihrs::ipc

namespace ihrs::ipc::detail {

/// Default time an endpoint waits for a peer to size/initialize a segment.
inline constexpr std::chrono::milliseconds kDefaultAttachTimeout{2000};

/// RAII owner of one mapped POSIX shared-memory segment.
///
/// - CreateExclusive: creates the segment and unlinks it on destruction. Throws
///   if a live process already owns the name; replaces a segment whose creator
///   died without cleaning up.
/// - AttachReadOnly: the segment must already exist.
///
/// A creator holds a flock() on the segment for its lifetime. The kernel drops
/// it when the process dies, which is how creator_alive() and CreateExclusive
/// tell a dead creator from an idle one. A fork()ed child shares the lock, so a
/// creator counts as alive until such children exit or exec too.
///
/// `size` is the size a creator gives the segment. Attaching waits (up to
/// `timeout`) until the segment is at least `size` bytes, so a reader never maps
/// a file the creator has not sized yet (touching it would raise SIGBUS), then
/// maps the creator's actual size.
/// Throws std::invalid_argument for a zero size and std::runtime_error on any
/// system-call failure or timeout; NoPublisherError if there is no creator.
///
/// Security: segments are created owner-only (0600), and attaching to a
/// segment owned by another user is refused (its contents cannot be trusted).
class ShmSegment {
public:
    enum class Mode { CreateExclusive, AttachReadOnly };

    ShmSegment(std::string name, std::size_t size, Mode mode,
               std::chrono::milliseconds timeout = kDefaultAttachTimeout);
    ~ShmSegment();

    ShmSegment(const ShmSegment&) = delete;
    ShmSegment& operator=(const ShmSegment&) = delete;
    ShmSegment(ShmSegment&&) = delete;
    ShmSegment& operator=(ShmSegment&&) = delete;

    [[nodiscard]] void* data() const noexcept { return ptr_; }
    [[nodiscard]] std::size_t size() const noexcept { return size_; }
    [[nodiscard]] bool is_creator() const noexcept { return is_creator_; }
    /// For attached segments: whether the creator still holds the segment.
    [[nodiscard]] bool creator_alive() const noexcept;
    [[nodiscard]] const std::string& name() const noexcept { return name_; }

private:
    void create_exclusive();
    void resize_new();
    void check_private();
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
