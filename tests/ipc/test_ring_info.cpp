#include <ihrs/ipc/detail/shm_segment.hpp>
#include <ihrs/ipc/ring_info.hpp>
#include <ihrs/ipc/shm_ring.hpp>

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <csignal>
#include <cstddef>
#include <cstring>
#include <optional>
#include <stdexcept>
#include <string>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>

namespace robot {
struct Wheel {
    double speed{0};
    int id{0};
    char tag[3]{};
};
} // namespace robot

using namespace ihrs::ipc;
using namespace std::chrono_literals;

namespace {

struct Hidden {
    int x{0};
};

std::optional<RingInfo> find(const std::string& segment) {
    for (const RingInfo& r : list_rings()) {
        if (r.segment == segment) {
            return r;
        }
    }
    return std::nullopt;
}

} // namespace

TEST(RingInfoTest, TypeNamesReadLikeTheSource) {
    EXPECT_EQ(detail::type_name<robot::Wheel>(), "robot::Wheel");
    EXPECT_EQ(detail::type_name<int>(), "int");
    EXPECT_EQ(detail::type_name<Hidden>(), "Hidden"); // no "{anonymous}::"
}

TEST(RingInfoTest, DescribesARing) {
    ShmRingPublisher<robot::Wheel> pub("/ihrs_test_info", 8, "/wheels");
    pub.publish({});
    pub.publish({});
    const auto info = inspect_ring("/ihrs_test_info");
    ASSERT_TRUE(info.has_value());
    EXPECT_EQ(info->segment, "/ihrs_test_info");
    EXPECT_EQ(info->topic, "/wheels");
    EXPECT_EQ(info->type, "robot::Wheel");
    EXPECT_EQ(info->element_size, sizeof(robot::Wheel));
    EXPECT_EQ(info->capacity, 8u);
    EXPECT_EQ(info->published, 2u);
    EXPECT_TRUE(info->publisher_alive);
}

TEST(RingInfoTest, LongTopicNamesAreCutNotOverrun) {
    ShmRingPublisher<int> pub("/ihrs_test_info_long", 2, "/" + std::string(500, 'a'));
    const auto info = inspect_ring("/ihrs_test_info_long");
    ASSERT_TRUE(info.has_value());
    EXPECT_EQ(info->topic, "/" + std::string(detail::kMaxTopicName - 1, 'a'));
    EXPECT_EQ(info->type, "int");
}

TEST(RingInfoTest, ListsRingsAndNothingElse) {
    detail::ShmSegment other("/ihrs_test_info_other", 4096, detail::ShmSegment::Mode::CreateExclusive);
    std::memset(other.data(), 'x', other.size());
    ShmRingPublisher<int> a("/ihrs_test_info_a", 2, "/a");
    {
        ShmRingPublisher<int> b("/ihrs_test_info_b", 2, "/b");
        EXPECT_TRUE(find("/ihrs_test_info_b").has_value());
    }
    EXPECT_TRUE(find("/ihrs_test_info_a").has_value());
    EXPECT_FALSE(find("/ihrs_test_info_b").has_value());
    EXPECT_FALSE(find("/ihrs_test_info_other").has_value());
    EXPECT_FALSE(inspect_ring("/ihrs_test_info_other").has_value());
    EXPECT_FALSE(inspect_ring("/ihrs_test_info_missing").has_value());
}

TEST(RingInfoTest, ShowsThatAPublisherDied) {
    const std::string name = "/ihrs_test_info_dead_" + std::to_string(::getpid());
    std::array<int, 2> fds{};
    ASSERT_EQ(::pipe(fds.data()), 0);
    const pid_t child = ::fork();
    ASSERT_GE(child, 0);
    if (child == 0) {
        ShmRingPublisher<int> pub(name, 2, "/dead");
        const bool ok = ::write(fds[1], "r", 1) == 1;
        ::pause();
        ::_exit(ok ? 0 : 1);
    }
    char ready = 0;
    ASSERT_EQ(::read(fds[0], &ready, 1), 1);
    EXPECT_TRUE(find(name).value().publisher_alive);
    ::kill(child, SIGKILL);
    ::waitpid(child, nullptr, 0);
    EXPECT_FALSE(find(name).value().publisher_alive);
    ::shm_unlink(name.c_str());
    ::close(fds[0]);
    ::close(fds[1]);
}

TEST(RawRingSubscriberTest, ReadsSamplesOfAnyType) {
    ShmRingPublisher<robot::Wheel> pub("/ihrs_test_raw", 4);
    RawRingSubscriber sub("/ihrs_test_raw");
    ASSERT_EQ(sub.info().element_size, sizeof(robot::Wheel));
    for (int i = 1; i <= 3; ++i) {
        pub.publish({i * 0.5, i, {'a', 'b', 'c'}});
    }
    std::vector<std::byte> bytes;
    for (int i = 1; i <= 3; ++i) {
        ASSERT_EQ(sub.receive(bytes, 0ms), Recv::Got);
        ASSERT_EQ(bytes.size(), sizeof(robot::Wheel));
        robot::Wheel w;
        std::memcpy(&w, bytes.data(), sizeof(w));
        EXPECT_EQ(w.speed, i * 0.5);
        EXPECT_EQ(w.id, i);
        EXPECT_EQ(w.tag[2], 'c');
    }
    EXPECT_EQ(sub.receive(bytes, 1ms), Recv::Empty);
    for (int i = 0; i < 6; ++i) {
        pub.publish({});
    }
    EXPECT_EQ(sub.receive(bytes, 0ms), Recv::Overwritten);
    EXPECT_EQ(sub.dropped(), 5u);
}

TEST(RawRingSubscriberTest, RejectsWhatIsNotARing) {
    detail::ShmSegment other("/ihrs_test_raw_other", 4096, detail::ShmSegment::Mode::CreateExclusive);
    std::memset(other.data(), 'x', other.size());
    EXPECT_THROW(RawRingSubscriber("/ihrs_test_raw_other", 0ms), std::runtime_error);
    EXPECT_THROW(RawRingSubscriber("/ihrs_test_raw_missing", 0ms), std::runtime_error);
}

TEST(RawRingSubscriberTest, RejectsADamagedHeader) {
    detail::ShmSegment segment("/ihrs_test_raw_bad", detail::ring_size<int>(4),
                               detail::ShmSegment::Mode::CreateExclusive);
    const auto accepted = [&](auto damage) {
        detail::init_ring<int>(segment.data(), 4);
        damage(*static_cast<detail::RingHeader*>(segment.data()));
        return inspect_ring("/ihrs_test_raw_bad").has_value();
    };
    EXPECT_TRUE(accepted([](detail::RingHeader&) {}));
    EXPECT_FALSE(accepted([](detail::RingHeader& h) { h.magic = 1; }));
    EXPECT_FALSE(accepted([](detail::RingHeader& h) { h.version = 1; }));
    EXPECT_FALSE(accepted([](detail::RingHeader& h) { h.element_size = 0; }));
    EXPECT_FALSE(accepted([](detail::RingHeader& h) { h.element_size = 4096; }));
    EXPECT_FALSE(accepted([](detail::RingHeader& h) { h.capacity = 8; }));
    EXPECT_FALSE(accepted([](detail::RingHeader& h) { h.capacity = 3; }));
}

// Regression: the buffer was sized from the live header, but the copy used the
// size checked on attach, so a header that shrank caused a heap overflow.
TEST(RawRingSubscriberTest, HeaderChangedAfterAttachIsIgnored) {
    detail::ShmSegment segment("/ihrs_test_raw_changed", detail::ring_size<robot::Wheel>(4),
                               detail::ShmSegment::Mode::CreateExclusive);
    detail::init_ring<robot::Wheel>(segment.data(), 4);
    detail::RingWriter<robot::Wheel> writer(segment.data());
    RawRingSubscriber sub("/ihrs_test_raw_changed");

    auto& header = *static_cast<detail::RingHeader*>(segment.data());
    header.element_size = 1;
    header.capacity = 1 << 20;
    writer.write({1.5, 7, {}});

    std::vector<std::byte> bytes;
    ASSERT_EQ(sub.receive(bytes, 0ms), Recv::Got);
    EXPECT_EQ(bytes.size(), sizeof(robot::Wheel));
    EXPECT_EQ(sub.info().element_size, sizeof(robot::Wheel));
    EXPECT_EQ(sub.info().capacity, 4u);
}

TEST(RawRingPublisherTest, TypedSubscribersReadItsSamples) {
    RawRingPublisher pub("/ihrs_test_raw_pub", 4, sizeof(robot::Wheel), "/raw/pub",
                         "f64,i32,str3");
    ShmRingSubscriber<robot::Wheel> sub("/ihrs_test_raw_pub");
    const robot::Wheel sent{2.5, 7, {'x', 'y', 'z'}};
    std::vector<std::byte> bytes(sizeof(sent));
    std::memcpy(bytes.data(), &sent, sizeof(sent));
    pub.publish(bytes);
    robot::Wheel got{};
    ASSERT_EQ(sub.receive(got, 1s), Recv::Got);
    EXPECT_EQ(got.speed, 2.5);
    EXPECT_EQ(got.id, 7);
    EXPECT_EQ(std::string(got.tag, 3), "xyz");

    const RingInfo info = inspect_ring("/ihrs_test_raw_pub").value();
    EXPECT_EQ(info.topic, "/raw/pub");
    EXPECT_EQ(info.type, "f64,i32,str3");
    EXPECT_EQ(info.capacity, 4U);
    EXPECT_EQ(info.published, 1U);
}

TEST(RawRingPublisherTest, OddSizesWrapAroundTheRing) {
    RawRingPublisher pub("/ihrs_test_raw_odd", 2, 13);
    RawRingSubscriber sub("/ihrs_test_raw_odd");
    std::vector<std::byte> got;
    for (int i = 0; i < 5; ++i) {
        const std::vector<std::byte> sent(13, std::byte(i + 1));
        pub.publish(sent);
        ASSERT_EQ(sub.receive(got, 1s), Recv::Got);
        EXPECT_EQ(got, sent);
    }
}

TEST(RawRingPublisherTest, RefusesBadSizesAndASecondPublisher) {
    EXPECT_THROW(RawRingPublisher("/ihrs_test_raw_bad", 3, 8), std::invalid_argument);
    EXPECT_THROW(RawRingPublisher("/ihrs_test_raw_bad", 4, 0), std::invalid_argument);
    EXPECT_THROW(RawRingPublisher("/ihrs_test_raw_bad", std::size_t{1} << 62, 8),
                 std::invalid_argument);
    RawRingPublisher pub("/ihrs_test_raw_bad", 4, 8);
    EXPECT_THROW(RawRingPublisher("/ihrs_test_raw_bad", 4, 8), std::runtime_error);
    EXPECT_THROW(pub.publish(std::vector<std::byte>(7)), std::invalid_argument);
}
