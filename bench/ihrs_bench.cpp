// One-way latency and throughput of the InHouseROS transports, printed as CSV.
//
// Publisher and subscriber are separate processes (except `core`, which is
// in-process). Each message carries its send time; CLOCK_MONOTONIC is shared
// by all processes on a machine, so the subscriber can subtract directly.
// Method and results: docs/benchmarks.md. bench/iceoryx2 mirrors this file.
#include <ihrs/core/context.hpp>
#include <ihrs/core/executor.hpp>
#include <ihrs/core/typed.hpp>
#include <ihrs/ipc/generic_shm_publisher.hpp>
#include <ihrs/ipc/generic_shm_subscriber.hpp>
#include <ihrs/ipc/shm_ring.hpp>
#include <ihrs/transport/udp_receiver.hpp>
#include <ihrs/transport/udp_sender.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace {

using namespace std::chrono_literals;
using clock_type = std::chrono::steady_clock;

constexpr std::uint64_t kWarmup = 100;         // samples not measured
constexpr std::uint64_t kIdleNs = 500'000'000; // the subscriber stops after this silence
constexpr std::size_t kRingCapacity = 256;
constexpr int kUdpPort = 19777;

std::uint64_t now_ns() {
    return static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(clock_type::now().time_since_epoch())
            .count());
}

template <std::size_t Size>
struct Msg {
    std::uint64_t seq{0}; // 0: not part of the measurement
    std::uint64_t sent_ns{0};
    std::array<std::byte, Size - 16> body{};
};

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
template <std::size_t Size, typename Send>
std::uint64_t publish_for(int rate, std::chrono::milliseconds duration, Send send) {
    auto msg = std::make_unique<Msg<Size>>();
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

// --- Transports ---------------------------------------------------------------
//
// Each has a publisher, constructed in the parent, and a static subscribe()
// that runs in the child: attach, call ready(), record until finished.

template <std::size_t Size>
struct LatestValue { // GenericSHM: both sides poll at `rate`
    using M = Msg<Size>;
    static constexpr std::size_t kSegment = sizeof(ihrs::ipc::detail::GenericLayout<M>);

    explicit LatestValue(const std::string& name) : name_(name) {}

    std::uint64_t run(int rate, std::chrono::milliseconds duration) {
        M msg;
        std::uint64_t seq = 0;
        const auto end = clock_type::now() + duration;
        ihrs::ipc::GenericSHMPublisher<M>* self = nullptr;
        ihrs::ipc::GenericSHMPublisher<M> pub(
            name_ + "_data", kSegment,
            [&](int) {
                if (clock_type::now() >= end) {
                    self->stop();
                    return msg; // repeat the last sample
                }
                msg.seq = ++seq;
                msg.sent_ns = now_ns();
                return msg;
            },
            rate);
        self = &pub;
        pub.run();
        return seq;
    }

    static void subscribe(const std::string& name, int rate, Recorder& rec, auto ready) {
        ready(); // run() creates the segment after this; attach below retries
        std::unique_ptr<ihrs::ipc::GenericSHMSubscriber<M>> sub;
        while (sub == nullptr) {
            try {
                sub = std::make_unique<ihrs::ipc::GenericSHMSubscriber<M>>(
                    name + "_data", kSegment,
                    [&](const M& m) { rec.add(m.seq, m.sent_ns); }, rate);
            } catch (const std::runtime_error&) {
                std::this_thread::sleep_for(1ms);
            }
        }
        std::thread worker([&] { sub->run(); });
        while (!rec.finished()) {
            std::this_thread::sleep_for(10ms);
        }
        sub->stop();
        worker.join();
    }

    std::string name_;
};

template <std::size_t Size, bool Spin>
struct Ring {
    using M = Msg<Size>;

    explicit Ring(const std::string& name) : pub(name, kRingCapacity) {}

    std::uint64_t run(int rate, std::chrono::milliseconds duration) {
        return publish_for<Size>(rate, duration, [this](const M& m) { pub.publish(m); });
    }

    static void subscribe(const std::string& name, int, Recorder& rec, auto ready) {
        std::unique_ptr<ihrs::ipc::ShmRingSubscriber<M>> sub;
        while (sub == nullptr) {
            try {
                sub = std::make_unique<ihrs::ipc::ShmRingSubscriber<M>>(name);
            } catch (const std::runtime_error&) {
                std::this_thread::sleep_for(1ms);
            }
        }
        ready();
        auto msg = std::make_unique<M>();
        const std::chrono::milliseconds timeout = Spin ? 0ms : 100ms;
        while (!rec.finished()) {
            const auto r = sub->receive(*msg, timeout);
            if (r == ihrs::ipc::Recv::Got || r == ihrs::ipc::Recv::Overwritten) {
                rec.add(msg->seq, msg->sent_ns);
            }
        }
    }

    ihrs::ipc::ShmRingPublisher<M> pub;
};

template <std::size_t Size>
struct Udp {
    using M = Msg<Size>;

    explicit Udp(const std::string&) {
        if (!sender.connect("127.0.0.1", kUdpPort)) {
            throw std::runtime_error("UDP connect failed");
        }
    }

    std::uint64_t run(int rate, std::chrono::milliseconds duration) {
        return publish_for<Size>(rate, duration, [this](const M& m) {
            sender.send(std::as_bytes(std::span<const M, 1>(&m, 1)));
        });
    }

    static void subscribe(const std::string&, int, Recorder& rec, auto ready) {
        ihrs::transport::UDPReceiver receiver(kUdpPort, [&](const std::string& data) {
            std::array<std::uint64_t, 2> head{};
            std::memcpy(head.data(), data.data(), sizeof(head));
            rec.add(head[0], head[1]);
        });
        std::thread worker([&] { receiver.run(); });
        ready();
        while (!rec.finished()) {
            std::this_thread::sleep_for(10ms);
        }
        receiver.stop();
        worker.join();
    }

    ihrs::transport::UDPSender sender;
};

// --- Runner -------------------------------------------------------------------

void print_row(const std::string& transport, std::size_t size, int rate, std::uint64_t sent,
               std::chrono::milliseconds duration, const Result& r) {
    const double secs = std::chrono::duration<double>(duration).count();
    std::cout << transport << ',' << size << ',' << (rate > 0 ? std::to_string(rate) : "max")
              << ',' << static_cast<double>(sent) / secs << ','
              << static_cast<double>(r.received) / secs << ',' << r.p50_us << ',' << r.p99_us
              << ',' << r.p999_us << ',' << r.max_us << std::endl;
}

template <typename Transport>
void run_case(const std::string& label, std::size_t size, int rate,
              std::chrono::milliseconds duration) {
    const std::string name = "/ihrs_bench_" + std::to_string(::getpid());
    std::array<int, 2> fds{};
    if (::pipe(fds.data()) != 0) {
        throw std::runtime_error("pipe failed");
    }
    // Fork first: the child must not inherit the publisher's segment lock.
    const pid_t child = ::fork();
    if (child < 0) {
        throw std::runtime_error("fork failed");
    }
    if (child == 0) {
        ::close(fds[0]);
        std::cout.rdbuf(nullptr); // library log lines would end up in the CSV
        Recorder rec;
        Transport::subscribe(name, rate, rec, [&] {
            const char ok = 'r';
            if (::write(fds[1], &ok, 1) != 1) {
                ::_exit(1);
            }
        });
        const Result r = rec.result();
        ::_exit(::write(fds[1], &r, sizeof(r)) == static_cast<ssize_t>(sizeof(r)) ? 0 : 1);
    }
    ::close(fds[1]);
    Transport transport(name);
    char ready = 0;
    Result r;
    std::uint64_t sent = 0;
    bool ok = ::read(fds[0], &ready, 1) == 1;
    if (ok) {
        sent = transport.run(rate, duration);
        ok = ::read(fds[0], &r, sizeof(r)) == static_cast<ssize_t>(sizeof(r));
    }
    ::close(fds[0]);
    ::waitpid(child, nullptr, 0);
    if (!ok) {
        throw std::runtime_error("subscriber process failed for " + label);
    }
    print_row(label, size, rate, sent, duration, r);
}

/// In-process: latency is dominated by the executor period (1 ms here).
template <std::size_t Size>
void run_core(int rate, std::chrono::milliseconds duration) {
    ihrs::core::Context ctx;
    auto node = ctx.create_node("bench");
    Recorder rec;
    auto sub = node.create_subscriber<Msg<Size>>(
        "/bench", [&](const Msg<Size>& m) { rec.add(m.seq, m.sent_ns); });
    auto pub = node.create_publisher<Msg<Size>>("/bench");
    ihrs::core::Executor exec(ctx);
    std::thread spinner([&] { exec.spin(1000.0); });
    const auto sent =
        publish_for<Size>(rate, duration, [&](const Msg<Size>& m) { pub->publish(m); });
    std::this_thread::sleep_for(50ms);
    exec.stop();
    spinner.join();
    print_row("core", Size, rate, sent, duration, rec.result());
}

template <std::size_t Size>
void run_size(std::chrono::milliseconds duration) {
    for (const int rate : {1000, 10000, 0}) {
        if (rate > 0) { // both are paced by design: no maximum-rate case
            run_core<Size>(rate, duration);
            run_case<LatestValue<Size>>("shm-latest", Size, rate, duration);
        }
        run_case<Ring<Size, false>>("shm-ring", Size, rate, duration);
        run_case<Ring<Size, true>>("shm-ring-spin", Size, rate, duration);
        run_case<Udp<Size>>("udp", Size, rate, duration);
    }
}

} // namespace

int main(int argc, char** argv) {
    try {
        const std::chrono::milliseconds duration(argc > 1 ? std::stoi(argv[1]) : 3000);
        std::cout << "transport,bytes,rate_hz,sent_per_s,received_per_s,p50_us,p99_us,p999_us,"
                     "max_us\n";
        run_size<64>(duration);
        run_size<4096>(duration);
        run_size<32768>(duration);
    } catch (const std::exception& e) {
        std::cerr << "ihrs_bench: " << e.what() << "\nUsage: ihrs_bench [milliseconds per case]\n";
        return 1;
    }
}
