#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

#include "ihrs/core/broker.hpp"
#include "ihrs/core/context.hpp"
#include "ihrs/core/node.hpp"

namespace ihrs::core {

/// Delivers messages as they arrive and drives a fixed-rate control loop over
/// a set of nodes and timers.
///
/// Each cycle, in order: run due timers, dispatch pending broker messages,
/// then call Node::on_update(dt) on every node. Until the next cycle the loop
/// sleeps, and wakes only for new messages, due timers or stop().
///
/// The Executor does not own its nodes; they must outlive spin(). It must not
/// outlive its Context.
/// spin() runs on the calling thread and is not reentrant.
///
/// Threading model (single-threaded, ROS 1-like): timers and node
/// callbacks all run on the spin() thread and never race each other.
/// add_timer()/cancel_timer() are thread-safe: call them before spin(), from
/// inside a callback, or from another thread. A timer cancelled from
/// another thread may still fire once if its callback was already running.
class Executor {
public:
    using TimerCallback = std::function<void()>;
    using TimerId = std::uint64_t;

    Executor() : Executor(Context::global()) {}

    explicit Executor(Context& context) : broker_(context.broker()) {}

    Executor(const Executor&) = delete;
    Executor& operator=(const Executor&) = delete;

    ~Executor() { stop(); }

    /// Registers a node and calls its on_init(). Null pointers are ignored.
    void add_node(Node* node);

    /// Runs until stop() is called. `hz` (> 0) is the rate of
    /// Node::on_update(); messages and timers do not wait for it. A late cycle does not
    /// delay the following ones, and missed cycles are not made up for.
    void spin(double hz);

    /// Requests the loop to exit; safe to call from any thread, from inside
    /// node/timer callbacks and from a signal handler. Does not wait for
    /// spin() to return.
    void stop() noexcept;

    /// Registers a periodic callback, independent of the spin rate. Throws
    /// std::invalid_argument if `period` is not positive. Returns an id usable
    /// with cancel_timer().
    [[nodiscard]] TimerId add_timer(std::chrono::duration<double> period, TimerCallback cb);

    /// Removes a timer. Safe to call from inside a timer callback.
    /// Unknown ids are ignored.
    void cancel_timer(TimerId id);

private:
    struct Timer {
        TimerId id;
        std::chrono::steady_clock::duration period;
        std::chrono::steady_clock::time_point next;
        TimerCallback cb;
        bool cancelled = false;
    };

    /// Runs the timers due at `now`. Returns when the next one is due.
    std::chrono::steady_clock::time_point run_timers(std::chrono::steady_clock::time_point now);

    Broker& broker_;
    std::atomic<bool> running_{true};
    std::vector<Node*> nodes_;
    std::mutex timers_mutex_; // guards timers_ and next_timer_id_
    std::vector<Timer> timers_;
    TimerId next_timer_id_ = 1;
};

} // namespace ihrs::core
