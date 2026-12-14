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

/// Writes the latest T produced by a callback into a shared-memory segment
/// at a fixed rate. The first publisher of a name creates the segment and
/// unlinks it on destruction; later ones attach.
///
/// Throws std::invalid_argument if `shm_size` cannot hold the layout and
/// std::runtime_error if the segment cannot be opened, or an attached
/// segment is not initialized within `attach_timeout`.
template <typename T>
class GenericSHMPublisher {
public:
    using Callback = std::function<T(int)>;

    GenericSHMPublisher(std::string shm_name, std::size_t shm_size, Callback cb, int rate = 10,
                        std::chrono::milliseconds attach_timeout = detail::kDefaultAttachTimeout)
        : segment_(std::move(shm_name), detail::checked_layout_size<T>(shm_size),
                   detail::ShmSegment::Mode::CreateOrAttach, attach_timeout,
                   sizeof(detail::GenericLayout<T>)), // peers may size it larger
          callback_(std::move(cb)),
          rate_(rate > 0 ? rate : 1) {
        if (segment_.is_creator()) {
            detail::init_layout(*data());
        } else if (!detail::wait_until(
                       [this] { return data()->initialized.load(std::memory_order_acquire); },
                       attach_timeout)) {
            throw std::runtime_error("shared memory segment '" + segment_.name() +
                                     "' was never initialized by its creator");
        }
    }

    GenericSHMPublisher(const GenericSHMPublisher&) = delete;
    GenericSHMPublisher& operator=(const GenericSHMPublisher&) = delete;

    /// Blocking publish loop at the configured rate until stop().
    void run() {
        int count = 0;
        const auto period = std::chrono::microseconds(1'000'000 / rate_);
        while (running_.load(std::memory_order_relaxed)) {
            const T msg = callback_(count++); // outside the lock
            if (detail::lock(data()->mutex) == detail::LockStatus::Error) {
                break;
            }
            // RecoveredAfterOwnerDeath is safe: the payload is fully
            // overwritten below.
            std::memcpy(&data()->payload, &msg, sizeof(T));
            pthread_mutex_unlock(&data()->mutex);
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
