#pragma once

#include <stdexcept>

namespace ihrs::ipc {

/// There is no publisher to attach to: none has started, it is not ready yet, or
/// it died. Trying again later may work.
class NoPublisherError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

} // namespace ihrs::ipc
