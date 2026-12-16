// One-way latency and throughput of the InHouseROS transports, printed as CSV.
//
// Publisher and subscriber are separate processes (except `core`, which is
// in-process). Each message carries its send time; CLOCK_MONOTONIC is shared
// by all processes on a machine, so the subscriber can subtract directly.
// Method and results: docs/benchmarks.md. bench/iceoryx2 and
// bench/ros2 run the same test on other systems.
#include "measure.hpp"

#include <ihrs/bridge/shm_ring_bridge.hpp>
#include <ihrs/core/context.hpp>
#include <ihrs/core/executor.hpp>
#include <ihrs/core/typed.hpp>
#include <ihrs/ipc/generic_shm_publisher.hpp>
#include <ihrs/ipc/generic_shm_subscriber.hpp>
#include <ihrs/ipc/shm_ring.hpp>
#include <ihrs/transport/udp_receiver.hpp>
#include <ihrs/transport/udp_sender.hpp>

#include <array>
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
using namespace ihrs::bench;

constexpr std::size_t kRingCapacity = 256;
constexpr int kUdpPort = 19777;
constexpr double kExecutorHz = 100.0; // a typical control loop; messages do not wait for it

template <std::size_t Size>
struct Msg {
    std::uint64_t seq{0}; // 0: not part of the measurement
    std::uint64_t sent_ns{0};
    std::array<std::byte, Size - 16> body{};
};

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
        return publish_for<M>(rate, duration, [this](const M& m) { pub.publish(m); });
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
        return publish_for<M>(rate, duration, [this](const M& m) {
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

/// The whole path between two nodes: topic, executor, ring, executor, topic.
template <std::size_t Size>
struct Topic {
    using M = Msg<Size>;

    explicit Topic(const std::string& name)
        : sink(node, "/bench", name, ihrs::core::QoS{}.with_depth(kRingCapacity)),
          pub(node.create_publisher<M>("/bench")), spinner([this] { exec.spin(kExecutorHz); }) {}

    ~Topic() {
        exec.stop();
        spinner.join();
    }

    std::uint64_t run(int rate, std::chrono::milliseconds duration) {
        return publish_for<M>(rate, duration, [this](const M& m) { pub->publish(m); });
    }

    static void subscribe(const std::string& name, int, Recorder& rec, auto ready) {
        ihrs::core::Context ctx;
        auto node = ctx.create_node("bench_sub");
        std::unique_ptr<ihrs::bridge::ShmRingTopicSource<M>> source;
        while (source == nullptr) {
            try {
                source = std::make_unique<ihrs::bridge::ShmRingTopicSource<M>>(node, "/bench", name);
            } catch (const std::runtime_error&) {
                std::this_thread::sleep_for(1ms);
            }
        }
        auto sub = node.create_subscriber<M>("/bench",
                                             [&](const M& m) { rec.add(m.seq, m.sent_ns); });
        ihrs::core::Executor exec(ctx);
        std::thread spinner([&] { exec.spin(kExecutorHz); });
        ready();
        while (!rec.finished()) {
            std::this_thread::sleep_for(10ms);
        }
        exec.stop();
        spinner.join();
    }

    ihrs::core::Context ctx;
    ihrs::core::NodeHandle node = ctx.create_node("bench_pub");
    ihrs::bridge::ShmRingTopicSink<M> sink;
    std::shared_ptr<ihrs::core::Pub<M>> pub;
    ihrs::core::Executor exec{ctx};
    std::thread spinner; // last: uses everything above
};

// --- Runner -------------------------------------------------------------------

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

/// In-process: from publish() to a callback on the executor thread.
template <std::size_t Size>
void run_core(int rate, std::chrono::milliseconds duration) {
    ihrs::core::Context ctx;
    auto node = ctx.create_node("bench");
    Recorder rec;
    auto sub = node.create_subscriber<Msg<Size>>(
        "/bench", [&](const Msg<Size>& m) { rec.add(m.seq, m.sent_ns); });
    auto pub = node.create_publisher<Msg<Size>>("/bench");
    ihrs::core::Executor exec(ctx);
    std::thread spinner([&] { exec.spin(kExecutorHz); });
    const auto sent =
        publish_for<Msg<Size>>(rate, duration, [&](const Msg<Size>& m) { pub->publish(m); });
    std::this_thread::sleep_for(50ms);
    exec.stop();
    spinner.join();
    print_row("core", Size, rate, sent, duration, rec.result());
}

template <std::size_t Size>
void run_size(std::chrono::milliseconds duration) {
    for (const int rate : {1000, 10000, 0}) {
        run_core<Size>(rate, duration);
        run_case<Topic<Size>>("topic", Size, rate, duration);
        if (rate > 0) { // paced by design: no maximum-rate case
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
