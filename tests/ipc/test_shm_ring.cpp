#include <ihrs/ipc/detail/seqlock_ring.hpp>
#include <ihrs/ipc/ring_info.hpp>
#include <ihrs/ipc/shm_ring.hpp>

#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <memory>
#include <new>
#include <span>
#include <string>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>

using namespace ihrs::ipc;
using namespace std::chrono_literals;

namespace {

/// Every word carries the sample number, so a torn copy is visible.
struct Block {
    std::array<std::uint64_t, 32> words{};

    static Block of(std::uint64_t n) {
        Block b;
        b.words.fill(n);
        return b;
    }
    [[nodiscard]] bool uniform() const {
        for (const auto w : words) {
            if (w != words[0]) {
                return false;
            }
        }
        return true;
    }
};

/// A size that is not a multiple of the 8-byte copy unit.
struct Odd {
    std::array<char, 13> bytes{};
};

/// Ring in ordinary memory.
template <typename T>
class HeapRing {
public:
    explicit HeapRing(std::size_t capacity)
        : size_(detail::ring_size<T>(capacity)),
          mem_(::operator new(size_, std::align_val_t{detail::kCacheLine})) {
        detail::init_ring<T>(mem_, capacity);
    }
    ~HeapRing() { ::operator delete(mem_, std::align_val_t{detail::kCacheLine}); }
    HeapRing(const HeapRing&) = delete;
    HeapRing& operator=(const HeapRing&) = delete;
    [[nodiscard]] void* get() const { return mem_; }

private:
    std::size_t size_;
    void* mem_;
};

/// Same size, different types.
struct Meters {
    double value = 0;
};
struct Seconds {
    double value = 0;
};

/// Version 2 of its layout.
struct Versioned {
    static constexpr std::uint32_t kTypeVersion = 2;
    double value = 0;
};

std::string unique_name(const std::string& tag) {
    return "/ihrs_ring_" + tag + "_" + std::to_string(::getpid());
}

} // namespace

// --- Ring core, plain memory -------------------------------------------------

TEST(SeqlockRingTest, DeliversSamplesInOrder) {
    HeapRing<int> mem(8);
    detail::RingWriter<int> writer(mem.get());
    detail::RingReader<int> reader(mem.get());

    int out = 0;
    EXPECT_EQ(reader.try_read(out), detail::ReadResult::None);
    for (int i = 1; i <= 5; ++i) {
        writer.write(i * 10);
    }
    for (int i = 1; i <= 5; ++i) {
        ASSERT_EQ(reader.try_read(out), detail::ReadResult::Next);
        EXPECT_EQ(out, i * 10);
    }
    EXPECT_EQ(reader.try_read(out), detail::ReadResult::None);
    EXPECT_EQ(reader.dropped(), 0u);
}

TEST(SeqlockRingTest, CopiesPayloadsThatAreNotWholeWords) {
    HeapRing<Odd> mem(2);
    detail::RingWriter<Odd> writer(mem.get());
    detail::RingReader<Odd> reader(mem.get());

    Odd in;
    for (std::size_t i = 0; i < in.bytes.size(); ++i) {
        in.bytes[i] = static_cast<char>('a' + i);
    }
    writer.write(in);
    Odd out;
    ASSERT_EQ(reader.try_read(out), detail::ReadResult::Next);
    EXPECT_EQ(out.bytes, in.bytes);
}

TEST(SeqlockRingTest, OverrunSkipsToNewestAndCountsLosses) {
    HeapRing<int> mem(4);
    detail::RingWriter<int> writer(mem.get());
    detail::RingReader<int> reader(mem.get());

    for (int i = 1; i <= 10; ++i) {
        writer.write(i);
    }
    int out = 0;
    ASSERT_EQ(reader.try_read(out), detail::ReadResult::Skipped);
    EXPECT_EQ(out, 10);
    EXPECT_EQ(reader.dropped(), 9u);
    EXPECT_EQ(reader.try_read(out), detail::ReadResult::None);
}

TEST(SeqlockRingTest, ReaderStartsWithSamplesPublishedAfterIt) {
    HeapRing<int> mem(4);
    detail::RingWriter<int> writer(mem.get());
    writer.write(1);
    detail::RingReader<int> late(mem.get());

    int out = 0;
    EXPECT_EQ(late.try_read(out), detail::ReadResult::None);
    writer.write(2);
    ASSERT_EQ(late.try_read(out), detail::ReadResult::Next);
    EXPECT_EQ(out, 2);
}

TEST(SeqlockRingTest, ReadersAreIndependent) {
    HeapRing<int> mem(4);
    detail::RingWriter<int> writer(mem.get());
    detail::RingReader<int> a(mem.get());
    detail::RingReader<int> b(mem.get());

    writer.write(7);
    int out = 0;
    ASSERT_EQ(a.try_read(out), detail::ReadResult::Next);
    out = 0;
    ASSERT_EQ(b.try_read(out), detail::ReadResult::Next);
    EXPECT_EQ(out, 7);
}

// A tiny ring and an unthrottled writer force constant overwriting while the
// reader copies. No accepted sample may mix two writes, samples must move
// forward, and every sample must be either received or counted as dropped.
TEST(SeqlockRingTest, NeverAcceptsTornSamplesUnderOverrun) {
    constexpr std::uint64_t kSamples = 300'000;
    HeapRing<Block> mem(2);
    detail::RingWriter<Block> writer(mem.get());
    detail::RingReader<Block> reader(mem.get());

    std::atomic<bool> done{false};
    std::thread producer([&] {
        for (std::uint64_t n = 1; n <= kSamples; ++n) {
            writer.write(Block::of(n));
        }
        done.store(true);
    });

    std::uint64_t received = 0;
    std::uint64_t torn = 0;
    std::uint64_t out_of_order = 0;
    std::uint64_t last = 0;
    Block out;
    for (;;) {
        const bool finished = done.load();
        if (reader.try_read(out) == detail::ReadResult::None) {
            if (finished) {
                break;
            }
            continue;
        }
        ++received;
        torn += out.uniform() ? 0u : 1u;
        out_of_order += out.words[0] > last ? 0u : 1u;
        last = out.words[0];
    }
    producer.join();

    EXPECT_EQ(torn, 0u);
    EXPECT_EQ(out_of_order, 0u);
    EXPECT_EQ(last, kSamples);
    EXPECT_EQ(received + reader.dropped(), kSamples);
}

// --- Shared-memory endpoints -------------------------------------------------

TEST(ShmRingTest, RoundTripKeepsEverySample) {
    ShmRingPublisher<int> pub(unique_name("trip"), 8);
    ShmRingSubscriber<int> sub(pub.name());
    for (int i = 1; i <= 8; ++i) {
        pub.publish(i);
    }
    int out = 0;
    for (int i = 1; i <= 8; ++i) {
        ASSERT_EQ(sub.receive(out, 0ms), Recv::Got);
        EXPECT_EQ(out, i);
    }
    EXPECT_EQ(sub.receive(out, 0ms), Recv::Empty);
}

TEST(ShmRingTest, ReportsOverwrittenWithNewestSample) {
    ShmRingPublisher<int> pub(unique_name("over"), 4);
    ShmRingSubscriber<int> sub(pub.name());
    for (int i = 1; i <= 20; ++i) {
        pub.publish(i);
    }
    int out = 0;
    EXPECT_EQ(sub.receive(out, 0ms), Recv::Overwritten);
    EXPECT_EQ(out, 20);
    EXPECT_EQ(sub.dropped(), 19u);
}

TEST(ShmRingTest, RejectsCapacityThatIsNotAPowerOfTwo) {
    EXPECT_THROW(ShmRingPublisher<int>(unique_name("cap"), 3), std::invalid_argument);
    EXPECT_THROW(ShmRingPublisher<int>(unique_name("cap"), 1), std::invalid_argument);
    EXPECT_THROW(ShmRingPublisher<int>(unique_name("cap"), 0), std::invalid_argument);
}

TEST(ShmRingTest, SubscriberWithoutPublisherThrows) {
    EXPECT_THROW(ShmRingSubscriber<int>(unique_name("none")), std::runtime_error);
}

TEST(ShmRingTest, RejectsDifferentElementSize) {
    ShmRingPublisher<int> pub(unique_name("elem"), 4);
    EXPECT_THROW(ShmRingSubscriber<Block>(pub.name(), 50ms), std::runtime_error);
}

TEST(ShmRingTest, TypeTagsAddTheVersion) {
    EXPECT_EQ(type_tag<Meters>(), "Meters");
    EXPECT_EQ(type_version<Meters>(), 0U);
    EXPECT_EQ(type_tag<Versioned>(), "Versioned@2");
    EXPECT_EQ((type_tag<std::array<Meters, 2>>()), "std::array<Meters, 2>");
}

TEST(ShmRingTest, RejectsAnotherTypeOfTheSameSize) {
    ShmRingPublisher<Meters> pub(unique_name("meters"), 4);
    try {
        ShmRingSubscriber<Seconds> sub(pub.name(), 50ms);
        FAIL() << "a Seconds reader accepted a Meters ring";
    } catch (const std::runtime_error& e) {
        const std::string what = e.what();
        EXPECT_NE(what.find("carries Meters"), std::string::npos) << what;
        EXPECT_NE(what.find("reads Seconds"), std::string::npos) << what;
    }
    EXPECT_NO_THROW(ShmRingSubscriber<Meters>(pub.name(), 50ms));
}

TEST(ShmRingTest, RejectsAnotherVersionOfTheType) {
    const auto name = unique_name("version");
    detail::ShmSegment ring(name, detail::ring_size<Versioned>(4),
                            detail::ShmSegment::Mode::CreateExclusive);
    detail::init_byte_ring(ring.data(), 4, sizeof(Versioned), "", "Versioned@3", true);
    EXPECT_THROW(ShmRingSubscriber<Versioned>(name, 50ms), std::runtime_error);
}

TEST(ShmRingTest, ReadsAnUntypedRingOfTheSameSize) {
    // As `ihrs topic pub` and bag replay write them: the type is for people.
    RawRingPublisher pub(unique_name("untyped"), 4, sizeof(Meters), "/m", "f64");
    ShmRingSubscriber<Seconds> sub(pub.name(), 50ms);
    const Meters m{2.5};
    pub.publish(std::as_bytes(std::span(&m, 1)));
    Seconds got;
    ASSERT_EQ(sub.receive(got, 100ms), Recv::Got);
    EXPECT_EQ(got.value, 2.5);
}

// Regression: a reader attaching without waiting, while the publisher sized the segment,
// was told "smaller than expected" (a runtime_error, which ring sources do not retry) instead
// of NoPublisherError. Seen in the demo's CI as a mux that would not start.
TEST(ShmRingTest, AttachingWhilePublisherStartsIsNoPublisherYet) {
    const auto name = unique_name("starting");
    int other = 0;
    std::string first;
    for (int i = 0; i < 1000 && other == 0; ++i) {
        std::atomic<bool> go{false};
        std::thread publisher([&] {
            while (!go.load()) {
            }
            ShmRingPublisher<double> pub(name, 4);
        });
        go.store(true);
        for (int k = 0; k < 50; ++k) {
            try {
                ShmRingSubscriber<double> sub(name, 0ms);
                break;
            } catch (const NoPublisherError&) {
                // not there yet, or already gone: a caller retries
            } catch (const std::runtime_error& e) {
                ++other;
                first = e.what();
                break;
            }
        }
        publisher.join();
    }
    EXPECT_EQ(other, 0) << first;
}

TEST(ShmRingTest, ReaderSeesHowOldThePublishersBeatIs) {
    ShmRingPublisher<Meters> pub(unique_name("beat"), 4);
    ShmRingSubscriber<Meters> sub(pub.name(), 50ms);
    EXPECT_FALSE(sub.beat_age().has_value()); // it has never beaten: not stalled
    pub.beat();
    ASSERT_TRUE(sub.beat_age().has_value());
    EXPECT_LT(*sub.beat_age(), 1s);
    pub.beat(std::chrono::steady_clock::now() - 5s);
    EXPECT_GE(*sub.beat_age(), 5s);
    const auto info = inspect_ring(pub.name());
    ASSERT_TRUE(info && info->beat_age);
    EXPECT_GE(*info->beat_age, 5s);
}

TEST(ShmRingTest, RejectsSegmentThatIsNotARing) {
    const auto name = unique_name("foreign");
    detail::ShmSegment other(name, 4096, detail::ShmSegment::Mode::CreateExclusive);
    std::memset(other.data(), 'x', other.size());
    EXPECT_THROW(ShmRingSubscriber<Block>(name, 50ms), std::runtime_error);
}

TEST(ShmRingTest, SecondPublisherIsRefusedAndFirstKeepsWorking) {
    ShmRingPublisher<int> pub(unique_name("dup"), 4);
    EXPECT_THROW(ShmRingPublisher<int>(pub.name(), 4), std::runtime_error);
    ShmRingSubscriber<int> sub(pub.name());
    pub.publish(5);
    int out = 0;
    EXPECT_EQ(sub.receive(out, 0ms), Recv::Got);
}

TEST(ShmRingTest, PublisherDoesNotReplaceALiveForeignSegment) {
    const auto name = unique_name("live");
    detail::ShmSegment other(name, 4096, detail::ShmSegment::Mode::CreateExclusive);
    EXPECT_THROW(ShmRingPublisher<int>(name, 4), std::runtime_error);
}

TEST(ShmRingTest, ReceiveTimesOutWhilePublisherIsIdle) {
    ShmRingPublisher<int> pub(unique_name("idle"), 4);
    ShmRingSubscriber<int> sub(pub.name());
    int out = 0;
    const auto t0 = std::chrono::steady_clock::now();
    EXPECT_EQ(sub.receive(out, 50ms), Recv::Empty);
    const auto waited = std::chrono::steady_clock::now() - t0;
    EXPECT_GE(waited, 50ms);
    EXPECT_LT(waited, 2s);
}

TEST(ShmRingTest, BlockedReceiveWakesOnPublish) {
    ShmRingPublisher<int> pub(unique_name("wake"), 4);
    ShmRingSubscriber<int> sub(pub.name());
    std::thread producer([&] {
        std::this_thread::sleep_for(50ms);
        pub.publish(42);
    });
    int out = 0;
    const auto t0 = std::chrono::steady_clock::now();
    EXPECT_EQ(sub.receive(out, 10s), Recv::Got);
    EXPECT_LT(std::chrono::steady_clock::now() - t0, 5s);
    EXPECT_EQ(out, 42);
    producer.join();
}

// Lock-step exchange: one lost wake-up would stall a 5 s receive.
TEST(ShmRingTest, PingPongLosesNoWakeUps) {
    constexpr int kRounds = 5000;
    ShmRingPublisher<int> ping(unique_name("ping"), 2);
    ShmRingPublisher<int> pong(unique_name("pong"), 2);
    ShmRingSubscriber<int> ping_sub(ping.name());
    ShmRingSubscriber<int> pong_sub(pong.name());

    std::thread echo([&] {
        int v = 0;
        for (int i = 0; i < kRounds; ++i) {
            if (ping_sub.receive(v, 5s) != Recv::Got) {
                return;
            }
            pong.publish(v);
        }
    });
    int ok = 0;
    for (int i = 0; i < kRounds; ++i) {
        int v = -1;
        ping.publish(i);
        if (pong_sub.receive(v, 5s) != Recv::Got || v != i) {
            break;
        }
        ++ok;
    }
    echo.join();
    EXPECT_EQ(ok, kRounds);
}

TEST(ShmRingTest, DrainsThenReportsDisconnectedWhenPublisherIsDestroyed) {
    auto pub = std::make_unique<ShmRingPublisher<int>>(unique_name("gone"), 4);
    ShmRingSubscriber<int> sub(pub->name());
    pub->publish(1);
    pub.reset();
    int out = 0;
    EXPECT_EQ(sub.receive(out, 0ms), Recv::Got);
    EXPECT_EQ(sub.receive(out, 0ms), Recv::Disconnected);
}

// A killed publisher never runs its destructor: the subscriber must still
// notice, and a restarted publisher must be able to take the name over.
TEST(ShmRingTest, SurvivesKilledPublisher) {
    const auto name = unique_name("kill");
    const pid_t child = ::fork();
    ASSERT_GE(child, 0);
    if (child == 0) {
        ShmRingPublisher<int> pub(name, 4);
        for (;;) {
            pub.publish(1);
            std::this_thread::sleep_for(1ms);
        }
    }

    std::unique_ptr<ShmRingSubscriber<int>> sub;
    for (int i = 0; i < 2000 && sub == nullptr; ++i) {
        try {
            sub = std::make_unique<ShmRingSubscriber<int>>(name);
        } catch (const std::runtime_error&) {
            std::this_thread::sleep_for(1ms); // child has not created it yet
        }
    }
    int out = 0;
    const bool alive = sub != nullptr && sub->receive(out, 5s) == Recv::Got;

    ::kill(child, SIGKILL);
    ::waitpid(child, nullptr, 0);
    ASSERT_TRUE(alive);

    auto status = Recv::Got;
    for (int i = 0; i < 10 && status != Recv::Disconnected; ++i) {
        status = sub->receive(out, 10ms);
    }
    EXPECT_EQ(status, Recv::Disconnected);

    ShmRingPublisher<int> restarted(name, 4);
    ShmRingSubscriber<int> fresh(name);
    restarted.publish(99);
    EXPECT_EQ(fresh.receive(out, 1s), Recv::Got);
    EXPECT_EQ(out, 99);
}

TEST(SeqlockRingTest, ReaderMayStartWithTheLatestSample) {
    HeapRing<int> mem(4);
    detail::RingReader<int> before(mem.get(), Start::Latest);
    detail::RingWriter<int> writer(mem.get());
    int got = 0;
    EXPECT_EQ(before.try_read(got), detail::ReadResult::None); // nothing there yet

    for (int i = 1; i <= 6; ++i) { // more than the ring holds
        writer.write(i);
    }
    detail::RingReader<int> late(mem.get(), Start::Latest);
    EXPECT_TRUE(late.has_new());
    ASSERT_EQ(late.try_read(got), detail::ReadResult::Next);
    EXPECT_EQ(got, 6);
    EXPECT_EQ(late.try_read(got), detail::ReadResult::None); // only once
    writer.write(7);
    ASSERT_EQ(late.try_read(got), detail::ReadResult::Next);
    EXPECT_EQ(got, 7);
    EXPECT_EQ(late.dropped(), 0u); // older samples were not asked for
}

TEST(ShmRingTest, SubscriberMayStartWithTheLatestSample) {
    const auto name = unique_name("latest");
    ShmRingPublisher<int> pub(name, 4);
    pub.publish(1);
    pub.publish(2);
    ShmRingSubscriber<int> latest(name, 0ms, Start::Latest);
    ShmRingSubscriber<int> next(name, 0ms);
    int got = 0;
    ASSERT_EQ(latest.receive(got, 0ms), Recv::Got);
    EXPECT_EQ(got, 2);
    EXPECT_EQ(next.receive(got, 0ms), Recv::Empty);
}
