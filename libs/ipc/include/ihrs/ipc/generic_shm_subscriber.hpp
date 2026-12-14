#pragma once

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstring>
#include <functional>
#include <stdexcept>
#include <string>
#include <thread>

#include "ihrs/ipc/detail/generic_layout.hpp"
#include "ihrs/ipc/detail/robust_mutex.hpp"
#include "ihrs/ipc/detail/shm_segment.hpp"

namespace ihrs::ipc {

/// Polls the latest T from a shared-memory segment created by a
/// GenericSHMPublisher<T> and passes each sample to a callback (latest-value
/// semantics: duplicates and skipped samples are possible). Never unlinks.
///
/// Throws std::runtime_error if the segment does not exist, is smaller than
/// `shm_size`, or is not initialized within `attach_timeout`.
template <typename T>
class GenericSHMSubscriber {
public:
    using Callback = std::function<void(const T&)>;

    GenericSHMSubscriber(std::string shm_name, std::size_t shm_size, Callback cb, int rate = 10,
                         std::chrono::milliseconds attach_timeout = detail::kDefaultAttachTimeout)
        : segment_(std::move(shm_name), detail::checked_layout_size<T>(shm_size),
                   detail::ShmSegment::Mode::Attach, attach_timeout,
                   sizeof(detail::GenericLayout<T>)), // peers may size it larger
          callback_(std::move(cb)),
          rate_(rate > 0 ? rate : 1) {
        if (!detail::wait_until(
                [this] { return data()->initialized.load(std::memory_order_acquire); },
                attach_timeout)) {
            throw std::runtime_error("shared memory segment '" + segment_.name() +
                                     "' was never initialized by its creator");
        }
    }

    GenericSHMSubscriber(const GenericSHMSubscriber&) = delete;
    GenericSHMSubscriber& operator=(const GenericSHMSubscriber&) = delete;

    /// Blocking poll loop at the configured rate until stop().
    void run() {
        const auto period = std::chrono::microseconds(1'000'000 / rate_);
        while (running_.load(std::memory_order_relaxed)) {
            const auto rc = detail::lock(data()->mutex);
            if (rc == detail::LockStatus::Error) {
                break;
            }
            if (rc == detail::LockStatus::RecoveredAfterOwnerDeath) {
                // Torn payload from the dead owner: skip this cycle.
                pthread_mutex_unlock(&data()->mutex);
                std::this_thread::sleep_for(period);
                continue;
            }
            T msg;
            std::memcpy(&msg, &data()->payload, sizeof(T));
            pthread_mutex_unlock(&data()->mutex);

            callback_(msg); // never under the lock
            std::this_thread::sleep_for(period);
        }
    }

    /// Requests run() to return; safe from any thread or a signal handler.
    void stop() noexcept { running_.store(false, std::memory_order_relaxed); }

    [[nodiscard]] const std::string& name() const noexcept { return segment_.name(); }

private:
    detail::GenericLayout<T>* data() const noexcept {
        return static_cast<detail::GenericLayout<T>*>(segment_.data());
    }

    detail::ShmSegment segment_;
    Callback callback_;
    int rate_;
    std::atomic<bool> running_{true};
};

} // namespace ihrs::ipc
