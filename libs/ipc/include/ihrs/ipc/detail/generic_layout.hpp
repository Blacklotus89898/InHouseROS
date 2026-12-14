#pragma once

#include <atomic>
#include <cstddef>
#include <pthread.h>
#include <stdexcept>
#include <string>
#include <type_traits>

#include "ihrs/ipc/detail/robust_mutex.hpp"

namespace ihrs::ipc::detail {

/// Segment layout shared by GenericSHMPublisher<T> and GenericSHMSubscriber<T>.
template <typename T>
struct GenericLayout {
    static_assert(std::is_trivially_copyable_v<T>,
                  "ihrs::ipc: shared-memory payloads must be trivially copyable");

    pthread_mutex_t mutex;
    std::atomic<bool> initialized;
    T payload;
};

/// Throws std::invalid_argument if `size` cannot hold the layout for T.
template <typename T>
std::size_t checked_layout_size(std::size_t size) {
    if (size < sizeof(GenericLayout<T>)) {
        throw std::invalid_argument("shared memory size " + std::to_string(size) +
                                    " is smaller than the segment layout (" +
                                    std::to_string(sizeof(GenericLayout<T>)) + " bytes)");
    }
    return size;
}

/// Initializes the robust, process-shared mutex in a freshly created segment
/// and publishes the `initialized` flag (release: peers see a ready mutex).
template <typename T>
void init_layout(GenericLayout<T>& layout) {
    pthread_mutexattr_t attr;
    pthread_mutexattr_init(&attr);
    pthread_mutexattr_setpshared(&attr, PTHREAD_PROCESS_SHARED);
    set_robust_attr(attr);
    const int rc = pthread_mutex_init(&layout.mutex, &attr);
    pthread_mutexattr_destroy(&attr);
    if (rc != 0) {
        throw std::runtime_error("pthread_mutex_init failed for shared memory segment");
    }
    layout.initialized.store(true, std::memory_order_release);
}

} // namespace ihrs::ipc::detail
