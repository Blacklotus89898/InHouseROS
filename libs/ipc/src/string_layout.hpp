#pragma once

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <pthread.h>

namespace ihrs::ipc::detail {

/// Fixed segment layout of the legacy string SHM endpoints (private).
struct StringLayout {
    static constexpr std::size_t kMessageCapacity = 1024;

    pthread_mutex_t mutex;
    std::atomic<bool> initialized;
    char message[kMessageCapacity];
};

/// The legacy API takes a size but its layout is fixed: never map less
/// than the layout (older callers pass 1024, which is too small).
inline std::size_t string_segment_size(std::size_t requested) {
    return std::max(requested, sizeof(StringLayout));
}

} // namespace ihrs::ipc::detail
