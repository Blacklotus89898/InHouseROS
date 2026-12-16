#include "ihrs/core/event_source.hpp"

#include <array>
#include <cerrno>
#include <climits>
#include <cstdlib>
#include <ctime>
#include <linux/futex.h>
#include <sys/syscall.h>
#include <unistd.h>

namespace ihrs::core::detail {

namespace {

static_assert(sizeof(std::atomic<std::uint32_t>) == sizeof(std::uint32_t));

// futex_waitv() is newer than the headers of some supported distributions.
constexpr long kSysFutexWaitv = 449; // the same on every architecture
constexpr std::uint32_t kFutex32 = 2;

struct Waiter { // struct futex_waitv
  std::uint64_t val;
  std::uint64_t uaddr;
  std::uint32_t flags;
  std::uint32_t reserved;
};

struct KernelTimespec { // struct __kernel_timespec
  std::int64_t sec;
  std::int64_t nsec;
};

} // namespace

bool futex_waitv_supported() noexcept {
  static const bool supported = [] {
    if (std::getenv("IHRS_NO_FUTEX_WAITV") != nullptr) {
      return false;
    }
    // Zero waiters: EINVAL where the call exists, ENOSYS or EPERM elsewhere.
    return ::syscall(kSysFutexWaitv, nullptr, 0, 0, nullptr, CLOCK_MONOTONIC) == -1 &&
           errno == EINVAL;
  }();
  return supported;
}

void futex_wait_any(std::span<const FutexWait> waits,
                    std::chrono::steady_clock::time_point deadline) noexcept {
  // steady_clock is CLOCK_MONOTONIC on Linux; both calls take an absolute time.
  const auto since = deadline.time_since_epoch();
  const auto secs = std::chrono::duration_cast<std::chrono::seconds>(since);
  const auto nsecs = std::chrono::duration_cast<std::chrono::nanoseconds>(since - secs);
  if (waits.size() == 1) {
    timespec ts{};
    ts.tv_sec = static_cast<time_t>(secs.count());
    ts.tv_nsec = static_cast<long>(nsecs.count());
    ::syscall(SYS_futex, waits[0].word, FUTEX_WAIT_BITSET, waits[0].expected, &ts, nullptr,
              FUTEX_BITSET_MATCH_ANY);
    return;
  }
  const KernelTimespec ts{secs.count(), nsecs.count()};
  std::array<Waiter, kMaxFutexWaits> waiters; // only the used part is filled in
  for (std::size_t i = 0; i < waits.size(); ++i) {
    waiters[i] = {waits[i].expected, reinterpret_cast<std::uintptr_t>(waits[i].word), kFutex32, 0};
  }
  ::syscall(kSysFutexWaitv, waiters.data(), waits.size(), 0, &ts, CLOCK_MONOTONIC);
}

void futex_wake_shared(std::atomic<std::uint32_t>& word) noexcept {
  const int saved = errno; // may run in a signal handler
  ::syscall(SYS_futex, &word, FUTEX_WAKE, INT_MAX, nullptr, nullptr, 0);
  errno = saved;
}

} // namespace ihrs::core::detail
