#include <ihrs/bridge/shm_ring_bridge.hpp>
#include <ihrs/bridge/udp_bridge.hpp>
#include <ihrs/core/context.hpp>
#include <ihrs/core/event_source.hpp>
#include <ihrs/core/executor.hpp>
#include <ihrs/core/log.hpp>
#include <ihrs/ipc/ring_info.hpp>

#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <iterator>
#include <memory>
#include <mutex>
#include <span>
#include <stdexcept>
#include <string>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <vector>

using namespace ihrs;

namespace {

struct Sample {
    double value{0.0};
    int seq{0};
};

/// Spins an executor until stopped (RAII helper for bridge tests).
class Spinner {
public:
    explicit Spinner(core::Context& ctx, double hz = 500.0)
        : exec_(ctx), thread_([this, hz] { exec_.spin(hz); }) {}
    ~Spinner() {
        exec_.stop();
        thread_.join();
    }

    Spinner(const Spinner&) = delete;
    Spinner& operator=(const Spinner&) = delete;

private:
    core::Executor exec_;
    std::thread thread_;
};

} // namespace

TEST(UdpBridgeTest, TopicThroughUdpLoopback) {
    core::Context ctx;
    auto node = ctx.create_node("t3");

    // Two directions use two topics: wiring one topic to both sides of a
    // UDP bridge would feed back into itself.
    bridge::UdpTopicSource<Sample> source(node, "/in", 0);
    bridge::UdpTopicSink<Sample> sink(node, "/out", "127.0.0.1", source.port());

    std::atomic<int> received{0};
    std::atomic<int> max_seq{0};
    const auto sub = node.create_subscriber<Sample>("/in", [&](const Sample& s) {
        ++received;
        int prev = max_seq.load();
        while (s.seq > prev && !max_seq.compare_exchange_weak(prev, s.seq)) {
        }
    });

    Spinner spinner(ctx);
    {
        auto pub = node.create_publisher<Sample>("/out");
        for (int i = 1; i <= 5; ++i) {
            pub->publish(Sample{2.5, i});
            std::this_thread::sleep_for(std::chrono::milliseconds(8));
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    EXPECT_GE(received.load(), 3);
    EXPECT_EQ(max_seq.load(), 5); // all samples, in order, through framing
}

namespace {
/// The size of Sample, but not a Sample.
struct NotSample {
    double other{0.0};
    int count{0};
};
} // namespace

// Each datagram carries the type's tag: one of another type, of the old bare format, too
// short to hold the header, or empty is dropped and counted.
TEST(UdpBridgeTest, SourceDropsDatagramsOfAnotherType) {
    core::Context ctx;
    auto node = ctx.create_node("tags");
    std::mutex logged_mutex;
    std::vector<std::pair<core::log::Level, std::string>> logged;
    core::log::set_sink([&](const core::log::Record& r) {
        const std::lock_guard lock(logged_mutex);
        logged.emplace_back(r.level, std::string(r.text));
    });
    bridge::UdpTopicSource<Sample> source(node, "/in", 0);
    bridge::UdpTopicSink<NotSample> sink(node, "/out", "127.0.0.1", source.port());
    std::atomic<int> received{0};
    const auto sub = node.create_subscriber<Sample>("/in", [&](const Sample&) { ++received; });

    Spinner spinner(ctx);
    node.create_publisher<NotSample>("/out")->publish(NotSample{1.0, 2});
    transport::UdpSender raw;
    ASSERT_TRUE(raw.connect("127.0.0.1", source.port()));
    const Sample bare{2.5, 1};
    (void)raw.send(std::as_bytes(std::span(&bare, 1)));
    const std::array<std::byte, 3> tiny{};
    (void)raw.send(std::span<const std::byte>(tiny));
    (void)raw.send(std::span<const std::byte>{}); // empty: reaches the source, is no Sample
    for (int i = 0; i < 200 && source.rejected() < 4; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    EXPECT_EQ(source.rejected(), 4U);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    EXPECT_EQ(received.load(), 0);
    core::log::set_sink({});
    const std::lock_guard lock(logged_mutex);
    ASSERT_EQ(logged.size(), 1U); // once, not for every datagram
    EXPECT_EQ(logged[0].first, core::log::Level::Warn);
    EXPECT_NE(logged[0].second.find("/in"), std::string::npos) << logged[0].second;
    EXPECT_NE(logged[0].second.find("dropping UDP datagrams"), std::string::npos);
}

namespace {
struct BigSample {
    int seq{0};
    char blob[3000]{};
};
} // namespace

// Regression: payloads larger than 1 KiB used to be truncated by the UDP
// receive buffer, and the framing layer then stalled forever.
TEST(UdpBridgeTest, LargePayloadThroughUdpLoopback) {
    core::Context ctx;
    auto node = ctx.create_node("big");

    bridge::UdpTopicSource<BigSample> source(node, "/big_in", 0);
    bridge::UdpTopicSink<BigSample> sink(node, "/big_out", "127.0.0.1", source.port());

    std::atomic<int> max_seq{0};
    std::atomic<bool> blob_ok{true};
    const auto sub = node.create_subscriber<BigSample>("/big_in", [&](const BigSample& s) {
        if (s.blob[0] != 'a' || s.blob[sizeof(s.blob) - 1] != 'z') {
            blob_ok = false;
        }
        max_seq = s.seq;
    });

    Spinner spinner(ctx);
    {
        auto pub = node.create_publisher<BigSample>("/big_out");
        for (int i = 1; i <= 5; ++i) {
            BigSample s;
            s.seq = i;
            s.blob[0] = 'a';
            s.blob[sizeof(s.blob) - 1] = 'z';
            pub->publish(s);
            std::this_thread::sleep_for(std::chrono::milliseconds(8));
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    EXPECT_EQ(max_seq.load(), 5);
    EXPECT_TRUE(blob_ok.load());
}

// --- Ring-backed shared memory ------------------------------------------------

namespace {

/// Polls `ready` for up to five seconds.
template <typename F>
bool eventually(F ready) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!ready()) {
        if (std::chrono::steady_clock::now() > deadline) {
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return true;
}

} // namespace

TEST(ShmRingBridgeTest, BurstCrossesSinkAndSourceWithoutLoss) {
    core::Context tx;
    core::Context rx;
    auto out = tx.create_node("out");
    auto in = rx.create_node("in");

    bridge::ShmRingTopicSink<Sample> sink(out, "/s", "/ihrs_test_ring_burst",
                                          core::QoS{}.with_depth(64));
    bridge::ShmRingTopicSource<Sample> source(in, "/s", "/ihrs_test_ring_burst");

    std::mutex mutex;
    std::vector<int> seen;
    auto sub = in.create_subscriber<Sample>("/s", [&](const Sample& s) {
        std::lock_guard<std::mutex> lock(mutex);
        seen.push_back(s.seq);
    });
    Spinner spin_tx(tx);
    Spinner spin_rx(rx);

    auto pub = out.create_publisher<Sample>("/s");
    std::vector<int> expected;
    for (int i = 1; i <= 50; ++i) {
        pub->publish(Sample{0.0, i});
        expected.push_back(i);
    }
    EXPECT_TRUE(eventually([&] {
        std::lock_guard<std::mutex> lock(mutex);
        return seen.size() == 50;
    }));
    std::lock_guard<std::mutex> lock(mutex);
    EXPECT_EQ(seen, expected);
    EXPECT_EQ(source.dropped(), 0u);
}

TEST(ShmRingBridgeTest, DepthBoundsTheQueue) {
    core::Context ctx;
    auto node = ctx.create_node("n");
    bridge::ShmRingTopicSink<Sample> sink(node, "/s", "/ihrs_test_ring_depth",
                                          core::QoS{}.with_depth(5)); // rounds up to 8
    ipc::ShmRingSubscriber<Sample> reader("/ihrs_test_ring_depth");
    auto pub = node.create_publisher<Sample>("/s");
    Sample out;

    for (int i = 1; i <= 8; ++i) {
        pub->publish(Sample{0.0, i});
    }
    ctx.broker().spin_once();
    for (int i = 1; i <= 8; ++i) {
        ASSERT_EQ(reader.receive(out, std::chrono::milliseconds(0)), ipc::Recv::Got);
        EXPECT_EQ(out.seq, i);
    }

    for (int i = 9; i <= 17; ++i) { // nine: one more than fits
        pub->publish(Sample{0.0, i});
    }
    ctx.broker().spin_once();
    ASSERT_EQ(reader.receive(out, std::chrono::milliseconds(0)), ipc::Recv::Overwritten);
    EXPECT_EQ(out.seq, 17);
}

TEST(ShmRingBridgeTest, SourceFollowsARestartedPublisher) {
    core::Context ctx;
    auto node = ctx.create_node("n");
    const std::string segment = "/ihrs_test_ring_restart";

    auto writer = std::make_unique<ipc::ShmRingPublisher<Sample>>(segment, 8);
    bridge::ShmRingTopicSource<Sample> source(node, "/s", segment);
    std::atomic<int> last{0};
    auto sub = node.create_subscriber<Sample>("/s", [&](const Sample& s) { last = s.seq; });
    Spinner spinner(ctx);

    writer->publish(Sample{0.0, 1});
    ASSERT_TRUE(eventually([&] { return last == 1; }));

    writer.reset();
    writer = std::make_unique<ipc::ShmRingPublisher<Sample>>(segment, 8);
    EXPECT_TRUE(eventually([&] {
        writer->publish(Sample{0.0, 2}); // repeated: the source may not be attached yet
        return last == 2;
    }));
}

TEST(ShmRingBridgeTest, SourceMayStartBeforeItsPublisher) {
    core::Context ctx;
    auto node = ctx.create_node("n");
    const std::string segment = "/ihrs_test_ring_early";
    std::atomic<int> last{0};
    auto sub = node.create_subscriber<Sample>("/s", [&](const Sample& s) { last = s.seq; });
    bridge::ShmRingTopicSource<Sample> source(node, "/s", segment);
    EXPECT_FALSE(source.connected());
    Spinner spinner(ctx);

    ipc::ShmRingPublisher<Sample> writer(segment, 8);
    ASSERT_TRUE(eventually([&] { return source.connected(); }));
    writer.publish(Sample{0.0, 1});
    EXPECT_TRUE(eventually([&] { return last == 1; }));
}

TEST(ShmRingBridgeTest, SourceOfAnotherTypeThrows) {
    core::Context ctx;
    auto node = ctx.create_node("n");
    ipc::ShmRingPublisher<int> writer("/ihrs_test_ring_type", 8);
    EXPECT_THROW(bridge::ShmRingTopicSource<Sample>(node, "/s", "/ihrs_test_ring_type"),
                 std::runtime_error);
}

// What a killed program leaves behind must not stop others from starting,
// even if its messages had another size.
TEST(ShmRingBridgeTest, SourceIgnoresTheRingOfADeadPublisher) {
    const std::string segment = "/ihrs_test_ring_dead";
    const pid_t child = ::fork();
    ASSERT_GE(child, 0);
    if (child == 0) {
        ipc::ShmRingPublisher<int> dead(segment, 8);
        ::_exit(0); // no destructor: the segment stays
    }
    ASSERT_EQ(::waitpid(child, nullptr, 0), child);
    ASSERT_TRUE(ipc::inspect_ring(segment).has_value());

    core::Context ctx;
    auto node = ctx.create_node("n");
    bridge::ShmRingTopicSource<Sample> source(node, "/s", segment);
    EXPECT_FALSE(source.connected());
    Spinner spinner(ctx);
    ipc::ShmRingPublisher<Sample> writer(segment, 8);
    EXPECT_TRUE(eventually([&] { return source.connected(); }));
}

TEST(ShmRingBridgeTest, SinkWritesInsidePublishWithoutAnExecutor) {
    core::Context ctx;
    auto node = ctx.create_node("n");
    bridge::ShmRingTopicSink<Sample> sink(node, "/s", "/ihrs_test_ring_direct");
    ipc::ShmRingSubscriber<Sample> reader("/ihrs_test_ring_direct");
    node.create_publisher<Sample>("/s")->publish(Sample{0.0, 5});
    Sample out;
    ASSERT_EQ(reader.receive(out, std::chrono::milliseconds(0)), ipc::Recv::Got);
    EXPECT_EQ(out.seq, 5);
}

// publish() may be called from any thread, but a ring has a single writer.
TEST(ShmRingBridgeTest, SinkAcceptsSeveralPublishingThreads) {
    constexpr int kThreads = 4;
    constexpr int kEach = 500;
    core::Context ctx;
    auto node = ctx.create_node("n");
    bridge::ShmRingTopicSink<Sample> sink(node, "/s", "/ihrs_test_ring_threads",
                                          core::QoS{}.with_depth(kThreads * kEach));
    ipc::ShmRingSubscriber<Sample> reader("/ihrs_test_ring_threads");
    std::vector<std::thread> threads;
    for (int t = 0; t < kThreads; ++t) {
        threads.emplace_back([&node, t] {
            auto pub = node.create_publisher<Sample>("/s");
            for (int i = 0; i < kEach; ++i) {
                pub->publish(Sample{static_cast<double>(t), i});
            }
        });
    }
    for (auto& t : threads) {
        t.join();
    }
    std::vector<int> next(kThreads, 0); // each thread's samples arrive in order
    Sample out;
    for (int i = 0; i < kThreads * kEach; ++i) {
        ASSERT_EQ(reader.receive(out, std::chrono::milliseconds(0)), ipc::Recv::Got);
        ASSERT_EQ(out.seq, next.at(static_cast<std::size_t>(out.value))++);
    }
}

TEST(ShmRingBridgeTest, SourceWakesTheExecutorAndNeedsNoThreadOfItsOwn) {
    const auto threads = [] {
        return std::distance(std::filesystem::directory_iterator("/proc/self/task"), {});
    };
    core::Context ctx;
    auto node = ctx.create_node("n");
    ipc::ShmRingPublisher<Sample> writer("/ihrs_test_ring_wake", 8);
    std::atomic<int> last{0};
    auto sub = node.create_subscriber<Sample>("/s", [&](const Sample& s) { last = s.seq; });
    Spinner spinner(ctx, 0.1); // 10 s cycle
    const auto before = threads();
    bridge::ShmRingTopicSource<Sample> source(node, "/s", "/ihrs_test_ring_wake");
    // Kernels before 5.16 cannot wait for several events and need a helper.
    EXPECT_EQ(threads() - before, core::detail::futex_waitv_supported() ? 0 : 1);

    for (int i = 1; i <= 5; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        writer.publish(Sample{0.0, i});
        ASSERT_TRUE(eventually([&] { return last == i; }));
    }
}

TEST(ShmRingBridgeTest, SourceCountsSamplesLostWhileTheExecutorWasBusy) {
    core::Context ctx;
    auto node = ctx.create_node("n");
    ipc::ShmRingPublisher<Sample> writer("/ihrs_test_ring_lost", 4);
    bridge::ShmRingTopicSource<Sample> source(node, "/s", "/ihrs_test_ring_lost");
    int last = 0;
    auto sub = node.create_subscriber<Sample>("/s", [&](const Sample& s) { last = s.seq; });
    for (int i = 1; i <= 10; ++i) {
        writer.publish(Sample{0.0, i});
    }
    ctx.broker().spin_once();
    EXPECT_EQ(last, 10);
    EXPECT_EQ(source.dropped(), 9u);
}

TEST(ShmRingBridgeTest, SinkNamesItsTopicInTheRing) {
    core::Context ctx;
    auto node = ctx.create_node("n");
    bridge::ShmRingTopicSink<Sample> sink(node, "/named", "/ihrs_test_ring_named");
    const auto info = ipc::inspect_ring("/ihrs_test_ring_named");
    ASSERT_TRUE(info.has_value());
    EXPECT_EQ(info->topic, "/named");
    EXPECT_EQ(info->type, "Sample");
}

// For topics that are published once, such as a map: neither side has to be
// first, and nobody has to repeat the message.
TEST(ShmRingBridgeTest, SourceMayStartWithTheLatestSample) {
    core::Context ctx;
    auto node = ctx.create_node("n");
    const std::string segment = "/ihrs_test_ring_latest";
    std::vector<int> got;
    std::mutex mutex;
    const auto received = [&](std::vector<int> expected) {
        return eventually([&] {
            std::lock_guard<std::mutex> lock(mutex);
            return got == expected;
        });
    };
    auto sub = node.create_subscriber<Sample>("/s", [&](const Sample& s) {
        std::lock_guard<std::mutex> lock(mutex);
        got.push_back(s.seq);
    });

    auto writer = std::make_unique<ipc::ShmRingPublisher<Sample>>(segment, 8);
    writer->publish(Sample{0.0, 1});
    writer->publish(Sample{0.0, 2});
    bridge::ShmRingTopicSource<Sample> source(node, "/s", segment, ipc::Start::Latest);
    Spinner spinner(ctx);
    EXPECT_TRUE(received({2}));

    // A new publisher may well publish before the source has found it.
    writer.reset();
    ASSERT_TRUE(eventually([&] { return !source.connected(); }));
    writer = std::make_unique<ipc::ShmRingPublisher<Sample>>(segment, 8);
    writer->publish(Sample{0.0, 3});
    EXPECT_TRUE(received({2, 3}));
}

// A sink beats while its node's executor runs. When that executor stops (a stuck program),
// the publisher is still alive, but a source reading it sees it stall.
TEST(ShmRingBridgeTest, SourceSeesASinkStallWhenItsExecutorStops) {
    const std::string segment = "/ihrs_test_ring_beat";
    core::Context writer_ctx;
    auto writer = writer_ctx.create_node("writer");
    bridge::ShmRingTopicSink<Sample> sink(writer, "/out", segment);
    auto writer_spin = std::make_unique<Spinner>(writer_ctx);

    core::Context reader_ctx;
    auto reader = reader_ctx.create_node("reader");
    bridge::ShmRingTopicSource<Sample> source(reader, "/in", segment);
    Spinner reader_spin(reader_ctx);
    for (int i = 0; i < 200 && !source.connected(); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    ASSERT_TRUE(source.connected());
    std::this_thread::sleep_for(std::chrono::milliseconds(400));
    ASSERT_TRUE(source.beat_age().has_value());
    EXPECT_LT(*source.beat_age(), std::chrono::milliseconds(300));
    EXPECT_FALSE(source.stalled(std::chrono::milliseconds(300)));

    writer_spin.reset(); // the program is alive, its executor is not
    for (int i = 0; i < 300 && !source.stalled(std::chrono::milliseconds(300)); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    EXPECT_TRUE(source.stalled(std::chrono::milliseconds(300)));
    EXPECT_TRUE(source.connected());
}

TEST(ShmRingBridgeTest, SinkWithoutAnExecutorDoesNotBeat) {
    core::Context ctx;
    auto node = ctx.create_node("n");
    bridge::ShmRingTopicSink<Sample> sink(node, "/quiet", "/ihrs_test_ring_quiet");
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    const auto info = ipc::inspect_ring("/ihrs_test_ring_quiet");
    ASSERT_TRUE(info.has_value());
    EXPECT_FALSE(info->beat_age.has_value()); // never beats: not stalled either
}
