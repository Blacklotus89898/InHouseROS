#include "ihrs/ipc/shm_publisher.hpp"

#include "ihrs/ipc/detail/robust_mutex.hpp"
#include "string_layout.hpp"

#include <csignal>
#include <cstring>
#include <pthread.h>
#include <unistd.h>

#include <iostream>
#include <stdexcept>

namespace ihrs::ipc {

namespace {
detail::StringLayout* layout(const detail::ShmSegment& segment) {
    return static_cast<detail::StringLayout*>(segment.data());
}
} // namespace

std::atomic<bool> SharedMemoryPublisher::signal_stop_{false};

SharedMemoryPublisher::SharedMemoryPublisher(std::string shm_name, std::size_t size, Callback cb,
                                             int rate)
    : segment_(std::make_unique<detail::ShmSegment>(std::move(shm_name),
                                                    detail::string_segment_size(size),
                                                    detail::ShmSegment::Mode::CreateOrAttach,
                                                    detail::kDefaultAttachTimeout,
                                                    sizeof(detail::StringLayout))),
      callback_(std::move(cb)),
      rate_(rate > 0 ? rate : 1) {
    initMutexIfCreator();
    setupSignalHandlers();
}

SharedMemoryPublisher::~SharedMemoryPublisher() { stop(); } // segment_ unmaps/unlinks

void SharedMemoryPublisher::run() {
    int count = 0;
    const auto delta = static_cast<useconds_t>(1'000'000 / rate_);
    detail::StringLayout* d = layout(*segment_);

    while (running_.load(std::memory_order_relaxed) &&
           !signal_stop_.load(std::memory_order_relaxed)) {
        const std::string msg = callback_(count++); // outside the lock
        if (detail::lock(d->mutex) == detail::LockStatus::Error) {
            break;
        }
        // RecoveredAfterOwnerDeath is safe here: we overwrite the whole
        // message below, so torn data from the dead owner is replaced.
        std::strncpy(d->message, msg.c_str(), sizeof(d->message) - 1);
        d->message[sizeof(d->message) - 1] = '\0';
        pthread_mutex_unlock(&d->mutex);

        std::cout << "[Publisher] Sent: " << msg << '\n';
        usleep(delta);
    }
}

void SharedMemoryPublisher::stop() { running_.store(false, std::memory_order_relaxed); }

void SharedMemoryPublisher::initMutexIfCreator() {
    detail::StringLayout* d = layout(*segment_);
    if (segment_->is_creator()) {
        pthread_mutexattr_t attr;
        pthread_mutexattr_init(&attr);
        pthread_mutexattr_setpshared(&attr, PTHREAD_PROCESS_SHARED);
        detail::set_robust_attr(attr);
        pthread_mutex_init(&d->mutex, &attr);
        pthread_mutexattr_destroy(&attr);
        d->initialized.store(true, std::memory_order_release);
    } else if (!detail::wait_until(
                   [d] { return d->initialized.load(std::memory_order_acquire); },
                   detail::kDefaultAttachTimeout)) {
        throw std::runtime_error("shared memory segment '" + segment_->name() +
                                 "' was never initialized by its creator");
    }
}

void SharedMemoryPublisher::signalHandler(int) {
    // Async-signal-safe: only an atomic store. Actual cleanup happens in
    // the destructor once run() observes the flag and returns.
    signal_stop_.store(true, std::memory_order_relaxed);
}

void SharedMemoryPublisher::setupSignalHandlers() {
    struct sigaction sa {};
    sa.sa_handler = signalHandler;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0;
    sigaction(SIGINT, &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);
}

} // namespace ihrs::ipc
