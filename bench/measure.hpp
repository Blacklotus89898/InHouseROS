#pragma once
// Pacing, latency statistics and CSV output shared by the C++ benchmarks.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace ihrs::bench {

using clock_type = std::chrono::steady_clock;

constexpr std::uint64_t kWarmup = 100;         // samples not measured
constexpr std::uint64_t kIdleNs = 500'000'000; // the subscriber stops after this silence

inline std::uint64_t now_ns() {
    return static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(clock_type::now().time_since_epoch())
            .count());
}

struct Result {
    std::uint64_t received{0};
    double p50_us{0}, p99_us{0}, p999_us{0}, max_us{0};
};

/// Collects the latency of each sample the first time it is seen.
class Recorder {
public:
    Recorder() { latencies_.reserve(1 << 20); }

    void add(std::uint64_t seq, std::uint64_t sent_ns) {
        const std::uint64_t now = now_ns();
        if (seq <= last_) {
            return; // duplicate (latest-value transport) or idle filler
        }
        last_ = seq;
        ++received_;
        if (seq > kWarmup) {
            latencies_.push_back(static_cast<double>(now - sent_ns) / 1000.0);
        }
        last_new_.store(now, std::memory_order_relaxed);
    }

    /// True once samples have arrived and then stopped for kIdleNs.
    [[nodiscard]] bool finished() const {
        const std::uint64_t t = last_new_.load(std::memory_order_relaxed);
        return t != 0 && now_ns() - t > kIdleNs;
    }

    [[nodiscard]] Result result() {
        Result r;
        r.received = received_;
        if (!latencies_.empty()) {
            std::sort(latencies_.begin(), latencies_.end());
            const auto at = [this](double q) {
                return latencies_[static_cast<std::size_t>(
                    q * static_cast<double>(latencies_.size() - 1))];
            };
            r.p50_us = at(0.5);
            r.p99_us = at(0.99);
            r.p999_us = at(0.999);
            r.max_us = latencies_.back();
        }
        return r;
    }

private:
    std::vector<double> latencies_;
    std::uint64_t last_ = 0;
    std::uint64_t received_ = 0;
    std::atomic<std::uint64_t> last_new_{0};
};

/// Calls send(msg) at `rate` Hz (0: without pause) and returns the count.
/// M needs the integer fields `seq` and `sent_ns`.
template <typename M, typename Send>
std::uint64_t publish_for(int rate, std::chrono::milliseconds duration, Send send) {
    auto msg = std::make_unique<M>();
    const auto end = clock_type::now() + duration;
    auto next = clock_type::now();
    while (clock_type::now() < end) {
        if (rate > 0) {
            next += std::chrono::nanoseconds(1'000'000'000 / rate);
            std::this_thread::sleep_until(next);
        }
        ++msg->seq;
        msg->sent_ns = now_ns();
        send(*msg);
    }
    return msg->seq;
}

inline void print_row(const std::string& transport, std::size_t size, int rate, std::uint64_t sent,
               std::chrono::milliseconds duration, const Result& r) {
    const double secs = std::chrono::duration<double>(duration).count();
    std::cout << transport << ',' << size << ',' << (rate > 0 ? std::to_string(rate) : "max")
              << ',' << static_cast<double>(sent) / secs << ','
              << static_cast<double>(r.received) / secs << ',' << r.p50_us << ',' << r.p99_us
              << ',' << r.p999_us << ',' << r.max_us << std::endl;
}

} // namespace ihrs::bench
