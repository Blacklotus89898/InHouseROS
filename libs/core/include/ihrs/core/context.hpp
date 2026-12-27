#pragma once

#include <string>

#include "ihrs/core/broker.hpp"

namespace ihrs::core {

class NodeHandle; // typed.hpp

/// Owns a Broker and is the composition root for a middleware instance.
///
/// A Context replaces global-state lookups: publishers, subscribers and
/// executors can be bound to a specific context (dependency injection in
/// tests, isolated buses in one process). Context::global() is the process-wide
/// default: default-constructed endpoints and executors use its broker.
class Context {
public:
    Context() = default;

    Context(const Context&) = delete;
    Context& operator=(const Context&) = delete;

    /// The broker owned by this context.
    [[nodiscard]] Broker& broker() noexcept { return broker_; }

    /// Creates a named handle for the typed topic API (see typed.hpp).
    [[nodiscard]] NodeHandle create_node(std::string name);

    /// Process-wide default context.
    [[nodiscard]] static Context& global() noexcept {
        static Context g;
        return g;
    }

private:
    Broker broker_;
};

} // namespace ihrs::core
