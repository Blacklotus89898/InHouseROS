#include "ihrs/core/executor.hpp"

#include <algorithm>
#include <stdexcept>

namespace ihrs::core {

namespace {

/// When to run something again that was due at `due` and ran at `now`. Being
/// late does not move later cycles; after missing some, one runs at once and
/// the others are skipped.
std::chrono::steady_clock::time_point
next_due(std::chrono::steady_clock::time_point due, std::chrono::steady_clock::duration period,
         std::chrono::steady_clock::time_point now) {
    return std::max(due + period, now);
}

} // namespace

void Executor::add_node(Node* node) {
    if (node == nullptr) {
        return;
    }
    nodes_.push_back(node);
    node->on_init();
}

Executor::TimerId Executor::add_timer(std::chrono::duration<double> period, TimerCallback cb) {
    const auto ticks = std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);
    if (ticks <= std::chrono::steady_clock::duration::zero()) {
        throw std::invalid_argument("timer period must be positive");
    }
    TimerId id = 0;
    {
        std::lock_guard<std::mutex> lock(timers_mutex_);
        id = next_timer_id_++;
        timers_.push_back(
            Timer{id, ticks, std::chrono::steady_clock::now() + ticks, std::move(cb), false});
    }
    broker_.wake_waiters(); // spin() may sleep past the new timer
    return id;
}

void Executor::cancel_timer(TimerId id) {
    std::lock_guard<std::mutex> lock(timers_mutex_);
    for (Timer& t : timers_) {
        if (t.id == id) {
            t.cancelled = true; // compacted at the end of the next run_timers()
            return;
        }
    }
}

std::chrono::steady_clock::time_point
Executor::run_timers(std::chrono::steady_clock::time_point now) {
    // Callbacks run without the lock held, so they may add/cancel timers
    // (and other threads may too) without invalidating any iteration.
    std::vector<TimerId> due;
    {
        std::lock_guard<std::mutex> lock(timers_mutex_);
        for (Timer& t : timers_) {
            if (!t.cancelled && now >= t.next) {
                t.next = next_due(t.next, t.period, now);
                due.push_back(t.id);
            }
        }
    }
    for (const TimerId id : due) {
        TimerCallback cb;
        {
            std::lock_guard<std::mutex> lock(timers_mutex_);
            const auto it = std::find_if(timers_.begin(), timers_.end(),
                                         [id](const Timer& t) { return t.id == id; });
            if (it != timers_.end() && !it->cancelled) {
                cb = it->cb; // an earlier callback this cycle may have cancelled it
            }
        }
        if (cb) {
            cb();
        }
    }
    std::lock_guard<std::mutex> lock(timers_mutex_);
    std::erase_if(timers_, [](const Timer& t) { return t.cancelled; });
    auto next = std::chrono::steady_clock::time_point::max();
    for (const Timer& t : timers_) {
        next = std::min(next, t.next);
    }
    return next;
}

void Executor::spin(double hz) {
    using clock = std::chrono::steady_clock;
    const auto period = std::chrono::duration_cast<clock::duration>(
        std::chrono::duration<double>(hz > 0.0 ? 1.0 / hz : 0.0));

    auto next_cycle = clock::now();
    for (;;) {
        // Read before everything that can end the wait below: stop(), timers.
        const std::uint32_t seen = broker_.wake_count();
        if (!running_.load(std::memory_order_relaxed)) {
            return;
        }
        const auto now = clock::now();
        const bool cycle_due = now >= next_cycle;
        if (cycle_due) {
            next_cycle = next_due(next_cycle, period, now);
        }
        const auto next_timer = run_timers(now);
        // One batch only: messages that callbacks publish wait for the next
        // pass, so they cannot hold up a cycle or stop().
        broker_.spin_once();
        if (cycle_due) {
            for (Node* node : nodes_) {
                node->on_update(std::chrono::duration<double>(period).count());
            }
        }
        broker_.wait_for_work(std::min(next_cycle, next_timer), seen);
    }
}

void Executor::stop() noexcept {
    running_.store(false, std::memory_order_relaxed);
    broker_.wake_waiters();
}

} // namespace ihrs::core
