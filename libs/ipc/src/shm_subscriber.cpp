#include "ihrs/ipc/shm_subscriber.hpp"

#include "ihrs/ipc/detail/robust_mutex.hpp"
#include "string_layout.hpp"

#include <csignal>
#include <cstring>
#include <pthread.h>
#include <unistd.h>

#include <stdexcept>

namespace ihrs::ipc {

std::atomic<bool> SharedMemorySubscriber::signal_stop_{false};

SharedMemorySubscriber::SharedMemorySubscriber(std::string shm_name, std::size_t size,
                                               Callback cb, int rate)
    : segment_(std::make_unique<detail::ShmSegment>(std::move(shm_name),
                                                    detail::string_segment_size(size),
                                                    detail::ShmSegment::Mode::Attach,
                                                    detail::kDefaultAttachTimeout,
                                                    sizeof(detail::StringLayout))),
      callback_(std::move(cb)),
      rate_(rate > 0 ? rate : 1) {
    waitForInitialization();
    setupSignalHandlers();
}

SharedMemorySubscriber::~SharedMemorySubscriber() { stop(); } // segment_ unmaps

void SharedMemorySubscriber::waitForInitialization() {
    auto* d = static_cast<detail::StringLayout*>(segment_->data());
    if (!detail::wait_until([d] { return d->initialized.load(std::memory_order_acquire); },
                            detail::kDefaultAttachTimeout)) {
        throw std::runtime_error("shared memory segment '" + segment_->name() +
                                 "' was never initialized by its creator");
    }
}

void SharedMemorySubscriber::run() {
    auto* d = static_cast<detail::StringLayout*>(segment_->data());
    const auto delta = static_cast<useconds_t>(1'000'000 / rate_);

    while (running_.load(std::memory_order_relaxed) &&
           !signal_stop_.load(std::memory_order_relaxed)) {
        const auto lock_rc = detail::lock(d->mutex);
        if (lock_rc == detail::LockStatus::Error) {
            break;
        }
        if (lock_rc == detail::LockStatus::RecoveredAfterOwnerDeath) {
            // Payload may be torn from the dead owner's interrupted write;
            // do not deliver it. Unlock and wait for a fresh publish.
            pthread_mutex_unlock(&d->mutex);
            usleep(delta);
            continue;
        }

        char buffer[detail::StringLayout::kMessageCapacity];
        std::strncpy(buffer, d->message, sizeof(buffer) - 1);
        buffer[sizeof(buffer) - 1] = '\0';
        pthread_mutex_unlock(&d->mutex);

        callback_(std::string(buffer));
        usleep(delta);
    }
}

void SharedMemorySubscriber::stop() { running_.store(false, std::memory_order_relaxed); }

void SharedMemorySubscriber::signalHandler(int) {
    // Async-signal-safe: only an atomic store. Actual cleanup happens in
    // the destructor once run() observes the flag and returns.
    signal_stop_.store(true, std::memory_order_relaxed);
}

void SharedMemorySubscriber::setupSignalHandlers() {
    struct sigaction sa {};
    sa.sa_handler = signalHandler;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0;
    sigaction(SIGINT, &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);
}

} // namespace ihrs::ipc
