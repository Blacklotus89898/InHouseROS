#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <span>

namespace ihrs::core {

/// Something outside the broker, such as a shared-memory ring, that an
/// executor can sleep on and then serve on its own thread.
///
/// Register it with Broker::add_source(). Both functions may be called from
/// different threads.
class EventSource {
public:
  /// What to wait for. Read `seen` from `word` before computing `ready`:
  /// a change in between then ends the wait instead of being missed.
  struct Watch {
    /// Futex word that changes when there is work. Null: nothing to sleep on.
    /// Shared ownership keeps it mapped while a thread sleeps on it.
    std::shared_ptr<const std::atomic<std::uint32_t>> word;
    std::uint32_t seen = 0;
    bool ready = false; // work is waiting: do not sleep
    /// Call dispatch() by this time even if nothing changed.
    std::chrono::steady_clock::time_point check_at = std::chrono::steady_clock::time_point::max();
  };

  virtual ~EventSource() = default;

  [[nodiscard]] virtual Watch watch() = 0;

  /// Handles waiting work, normally by publishing it. Must not block, should
  /// do a bounded amount per call, and must move `check_at` once it has passed.
  virtual void dispatch() = 0;
};

namespace detail {

struct FutexWait {
  const std::atomic<std::uint32_t>* word;
  std::uint32_t expected;
};

/// The most words one futex_wait_any() call accepts.
inline constexpr std::size_t kMaxFutexWaits = 128;

/// Whether futex_wait_any() accepts more than one word: Linux 5.16 or newer,
/// and IHRS_NO_FUTEX_WAITV not set in the environment (used by tests).
[[nodiscard]] bool futex_waitv_supported() noexcept;

/// Sleeps while every word holds its expected value, at most until `deadline`.
/// May return early. Works on words shared between processes.
void futex_wait_any(std::span<const FutexWait> waits,
                    std::chrono::steady_clock::time_point deadline) noexcept;

/// Wakes every thread sleeping on `word`, in any process.
void futex_wake_shared(std::atomic<std::uint32_t>& word) noexcept;

} // namespace detail
} // namespace ihrs::core
