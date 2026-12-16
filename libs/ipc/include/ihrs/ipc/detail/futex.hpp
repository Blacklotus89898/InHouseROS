#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>

namespace ihrs::ipc::detail {

/// Sleeps while `word` equals `expected`, for at most `timeout`. May return
/// early; callers re-check their condition. Works across processes and on
/// read-only mappings.
void futex_wait(const std::atomic<std::uint32_t>& word, std::uint32_t expected,
                std::chrono::nanoseconds timeout) noexcept;

/// Wakes every thread sleeping on `word`, in any process.
void futex_wake_all(std::atomic<std::uint32_t>& word) noexcept;

} // namespace ihrs::ipc::detail
