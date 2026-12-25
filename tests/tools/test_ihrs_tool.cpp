// Runs the `ihrs` program itself. IHRS_TOOL is its path, set by CMake.
#include <ihrs/ipc/ring_info.hpp>
#include <ihrs/ipc/shm_ring.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <sstream>
#include <string>
#include <csignal>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>
#include <thread>

#include "bag.hpp"

using namespace std::chrono_literals;

namespace {

struct Pose {
    double x{0};
    int seq{0};
};

struct Output {
    int status;
    std::string text; // stdout and stderr
};

Output run(const std::string& args) {
    FILE* pipe = ::popen((std::string(IHRS_TOOL) + " " + args + " 2>&1").c_str(), "r");
    Output out{-1, ""};
    char buffer[256];
    while (std::fgets(buffer, sizeof(buffer), pipe) != nullptr) {
        out.text += buffer;
    }
    out.status = WEXITSTATUS(::pclose(pipe));
    return out;
}

/// Publishes at about 200 Hz until destroyed.
class Robot {
public:
    Robot(const std::string& segment, const std::string& topic)
        : pub_(segment, 16, topic), thread_([this] {
              for (int i = 1; !stop_; ++i) {
                  pub_.publish({0.5, i});
                  std::this_thread::sleep_for(5ms);
              }
          }) {}
    ~Robot() {
        stop_ = true;
        thread_.join();
    }

private:
    ihrs::ipc::ShmRingPublisher<Pose> pub_;
    std::atomic<bool> stop_{false};
    std::thread thread_;
};

#define EXPECT_HAS(text, part) EXPECT_NE((text).find(part), std::string::npos) << (text)

} // namespace

TEST(IhrsToolTest, ListShowsAStalledPublisher) {
    ihrs::ipc::ShmRingPublisher<Pose> pub("/ihrs_test_tool_stalled", 4, "/tool/stuck");
    pub.beat(std::chrono::steady_clock::now() - 5s); // alive, but its last beat was 5 s ago
    const Output out = run("topic list");
    EXPECT_EQ(out.status, 0);
    EXPECT_HAS(out.text, "stalled 5.");
}

TEST(IhrsToolTest, ListShowsTopics) {
    Robot robot("/ihrs_test_tool_list", "/tool/pose");
    const Output out = run("topic list");
    EXPECT_EQ(out.status, 0);
    EXPECT_HAS(out.text, "/tool/pose");
    EXPECT_HAS(out.text, "Pose");
    EXPECT_HAS(out.text, "/ihrs_test_tool_list");
}

TEST(IhrsToolTest, EchoDecodesFields) {
    Robot robot("/ihrs_test_tool_echo", "/tool/echo");
    const Output out = run("topic echo /tool/echo --count 3 --as f64,i32");
    EXPECT_EQ(out.status, 0);
    EXPECT_HAS(out.text, "0.5 ");
    EXPECT_EQ(std::count(out.text.begin(), out.text.end(), '\n'), 3) << out.text;
}

TEST(IhrsToolTest, EchoAcceptsTheSegmentNameAndDumpsHex) {
    Robot robot("/ihrs_test_tool_hex", "/tool/hex");
    const Output out = run("topic echo /ihrs_test_tool_hex --count 1");
    EXPECT_EQ(out.status, 0);
    EXPECT_HAS(out.text, "0000  00 00 00 00 00 00 e0 3f"); // 0.5
}

TEST(IhrsToolTest, HzMeasuresTheRate) {
    Robot robot("/ihrs_test_tool_hz", "/tool/hz");
    const Output out = run("topic hz /tool/hz --for 1");
    EXPECT_EQ(out.status, 0);
    const double rate = std::strtod(out.text.c_str(), nullptr);
    EXPECT_GT(rate, 20.0) << out.text;
    EXPECT_LT(rate, 250.0) << out.text;
}

TEST(IhrsToolTest, ErrorsExitWithOneAndSayWhy) {
    Robot robot("/ihrs_test_tool_err", "/tool/err");
    Output out = run("topic echo /no/such/topic");
    EXPECT_EQ(out.status, 1);
    EXPECT_HAS(out.text, "/no/such/topic");
    out = run("topic echo /tool/err --as f64 --count 1"); // 8 bytes, not 16
    EXPECT_EQ(out.status, 1);
    EXPECT_HAS(out.text, "16");
    out = run("topic echo /tool/err --count nonsense");
    EXPECT_EQ(out.status, 1);
    out = run("topic fly");
    EXPECT_EQ(out.status, 1);
    EXPECT_HAS(out.text, "Usage");
}

TEST(IhrsToolTest, TwoRingsWithOneTopicNeedTheSegmentName) {
    Robot a("/ihrs_test_tool_two_a", "/tool/two");
    Robot b("/ihrs_test_tool_two_b", "/tool/two");
    const Output out = run("topic echo /tool/two --count 1");
    EXPECT_EQ(out.status, 1);
    EXPECT_HAS(out.text, "/ihrs_test_tool_two_a");
    EXPECT_HAS(out.text, "/ihrs_test_tool_two_b");
}

namespace {

/// The line of `text` that starts with `start`; empty if there is none.
std::string line_of(const std::string& text, const std::string& start) {
    const auto at = ("\n" + text).find("\n" + start);
    return at == std::string::npos ? "" : text.substr(at, text.find('\n', at) - at);
}

} // namespace

TEST(IhrsToolTest, TopShowsTheRateAndLatestValuesOfEveryTopic) {
    Robot robot("/ihrs_test_tool_top", "/tool/top");
    ihrs::ipc::ShmRingPublisher<Pose> once("/ihrs_test_tool_once", 4, "/tool/once");
    once.publish({1.0 / 3.0, 7}); // before `top` starts
    const Output out = run("topic top --as /tool/top=f64,i32 --as /tool/once=f64,i32 --for 1");
    EXPECT_EQ(out.status, 0);
    EXPECT_HAS(line_of(out.text, "TOPIC"), "HZ");

    std::istringstream moving(line_of(out.text, "/tool/top "));
    std::string topic, type, state;
    double rate = 0, sent = 0, x = 0;
    int seq = 0;
    ASSERT_TRUE(moving >> topic >> type >> rate >> sent >> state >> x >> seq) << out.text;
    EXPECT_EQ(type, "Pose");
    EXPECT_GT(rate, 20.0);
    EXPECT_LT(rate, 250.0);
    EXPECT_EQ(state, "alive");
    EXPECT_EQ(x, 0.5);
    EXPECT_GT(seq, 1);

    EXPECT_HAS(line_of(out.text, "/tool/once "), " 0.0 ");
    EXPECT_HAS(line_of(out.text, "/tool/once "), " 0.33333 7");
    EXPECT_EQ(out.text.find('\x1b'), std::string::npos); // control codes are for terminals
}

TEST(IhrsToolTest, TopShowsBytesWithoutAFormatAndExplainsAWrongOne) {
    ihrs::ipc::ShmRingPublisher<Pose> raw("/ihrs_test_tool_raw", 4, "/tool/raw");
    ihrs::ipc::ShmRingPublisher<Pose> wrong("/ihrs_test_tool_wrong", 4, "/tool/wrong");
    ihrs::ipc::ShmRingPublisher<Pose> silent("/ihrs_test_tool_silent", 4, "/tool/silent");
    raw.publish({0.5, 1});
    wrong.publish({0.5, 1});
    const Output out = run("topic top --as /tool/wrong=f64 --as /tool/absent=f64 --for 1");
    EXPECT_EQ(out.status, 0);
    EXPECT_HAS(line_of(out.text, "/tool/raw "), "00 00 00 00 00 00 e0 3f 01");
    EXPECT_HAS(line_of(out.text, "/tool/wrong "), "8 bytes");
    EXPECT_HAS(line_of(out.text, "/tool/silent "), " 0 ");
    EXPECT_HAS(line_of(out.text, "/tool/absent "), "missing");
}

TEST(IhrsToolTest, TopRefusesBadOptions) {
    for (const char* bad : {"--as f64", "--as =f64", "--as /a=f16", "--for 0", "--count 1", "/a"}) {
        EXPECT_EQ(run(std::string("topic top ") + bad).status, 1) << bad;
    }
}

namespace {

/// Waits up to 5 s for `segment` to hold a ring; false if it does not.
bool wait_for_ring(const std::string& segment) {
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (!ihrs::ipc::inspect_ring(segment)) {
        if (std::chrono::steady_clock::now() > deadline) {
            return false;
        }
        std::this_thread::sleep_for(5ms);
    }
    return true;
}

/// Runs `ihrs <args>` on a thread, which it joins when destroyed.
class Background {
public:
    explicit Background(std::string args)
        : thread_([args = std::move(args)] {
              const Output out = run(args);
              EXPECT_EQ(out.status, 0) << out.text;
          }) {}
    ~Background() { thread_.join(); }

private:
    std::thread thread_;
};

/// The first sample of `segment` (Start::Latest).
Pose first_pose(const std::string& segment) {
    ihrs::ipc::ShmRingSubscriber<Pose> sub(segment, 1000ms, ihrs::ipc::Start::Latest);
    Pose got{-1, -1};
    EXPECT_EQ(sub.receive(got, 1s), ihrs::ipc::Recv::Got);
    return got;
}

} // namespace

TEST(IhrsToolTest, PubSendsValuesThatTypedSubscribersRead) {
    const Background tool("topic pub /tool/pub 0.5 7 --as f64,i32 --segment "
                          "/ihrs_test_tool_pub --rate 200 --count 200");
    ASSERT_TRUE(wait_for_ring("/ihrs_test_tool_pub"));
    const Pose got = first_pose("/ihrs_test_tool_pub");
    EXPECT_EQ(got.x, 0.5);
    EXPECT_EQ(got.seq, 7);
}

TEST(IhrsToolTest, PubRefusesATopicWithALivePublisher) {
    Robot robot("/ihrs_test_tool_pub_live", "/tool/pub_live");
    const Output out = run("topic pub /tool/pub_live 1 2 --as f64,i32 --count 1");
    EXPECT_EQ(out.status, 1);
    EXPECT_HAS(out.text, "already has a publisher");
}

TEST(IhrsToolTest, PubExplainsBadValuesAndMissingFields) {
    Output out = run("topic pub /ihrs_test_tool_pub_bad 1 --as f64,i32 --count 1");
    EXPECT_EQ(out.status, 1);
    EXPECT_HAS(out.text, "takes 2 values");
    out = run("topic pub /ihrs_test_tool_pub_bad 1 2 --count 1");
    EXPECT_EQ(out.status, 1);
    EXPECT_HAS(out.text, "--as");
    out = run("topic pub /ihrs_test_tool_pub_bad 1 2 --as f64,i32 --rate fast");
    EXPECT_EQ(out.status, 1);
    EXPECT_HAS(out.text, "Usage");
}

namespace {

/// Runs `ihrs <args>`, kills it with SIGKILL once `segment` exists, and waits
/// until the ring shows its publisher dead.
void run_and_kill(const std::vector<std::string>& args, const std::string& segment) {
    const pid_t child = ::fork();
    ASSERT_GE(child, 0);
    if (child == 0) {
        std::vector<char*> argv{const_cast<char*>(IHRS_TOOL)};
        for (const std::string& a : args) {
            argv.push_back(const_cast<char*>(a.c_str()));
        }
        argv.push_back(nullptr);
        ::execv(IHRS_TOOL, argv.data());
        ::_exit(127);
    }
    EXPECT_TRUE(wait_for_ring(segment));
    ::kill(child, SIGKILL);
    ::waitpid(child, nullptr, 0);
    // The kernel may drop the dead process's lock a moment after waitpid()
    // returns (seen under ThreadSanitizer, whose runtime adds a thread).
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (ihrs::ipc::inspect_ring(segment).value().publisher_alive &&
           std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(5ms);
    }
}

} // namespace

TEST(IhrsToolTest, PubTakesOverADeadTopicAndRemembersItsFields) {
    const std::string segment = "/ihrs_test_tool_pub_dead_" + std::to_string(::getpid());
    run_and_kill({"topic", "pub", "/tool/pub_dead", "1", "2", "--as", "f64,i32", "--segment",
                  segment},
                 segment);
    ASSERT_FALSE(ihrs::ipc::inspect_ring(segment).value().publisher_alive);

    {
        // No --as: a ring made by pub carries its fields as its type.
        const Background tool("topic pub /tool/pub_dead 3.5 9 --rate 200 --count 200");
        std::this_thread::sleep_for(200ms); // until it has replaced the dead ring
        const Pose got = first_pose(segment);
        EXPECT_EQ(got.x, 3.5);
        EXPECT_EQ(got.seq, 9);
    }

    // Bytes that do not match are refused.
    run_and_kill({"topic", "pub", "/tool/pub_dead", "1", "2", "--as", "f64,i32", "--segment",
                  segment},
                 segment);
    const Output out = run("topic pub /tool/pub_dead 1 --as f64 --count 1");
    EXPECT_EQ(out.status, 1);
    EXPECT_HAS(out.text, "16");
    ::shm_unlink(segment.c_str());
}

namespace {

std::string bag_file(const std::string& name) {
    return "/tmp/ihrs_test_bag_" + name + "_" + std::to_string(::getpid());
}

/// Counts the samples `ihrs bag info` shows for `topic`.
long samples_in(const std::string& file, const std::string& topic) {
    std::istringstream lines(run("bag info " + file).text);
    std::string line;
    while (std::getline(lines, line)) {
        std::istringstream words(line);
        std::string name, type, bytes;
        long samples = -1;
        if (words >> name >> type >> bytes >> samples && name == topic) {
            return samples;
        }
    }
    return -1;
}

} // namespace

TEST(IhrsToolTest, BagRecordsAndPlaysBackInOrderAndOnTime) {
    const std::string segment = "/ihrs_test_tool_bag_" + std::to_string(::getpid());
    const std::string file = bag_file("play");
    {
        Robot robot(segment, "/tool/bag");
        const Output out = run("bag record " + file + " /tool/bag --for 1");
        ASSERT_EQ(out.status, 0) << out.text;
        EXPECT_HAS(out.text, "/tool/bag: ");
    }
    const long recorded = samples_in(file, "/tool/bag");
    EXPECT_GT(recorded, 100); // 200 Hz for a second, give or take a slow machine
    EXPECT_HAS(run("bag info " + file).text, "Pose");

    // Twice as fast: about half a second.
    const auto began = std::chrono::steady_clock::now();
    std::vector<int> seqs;
    {
        const Background tool("bag play " + file + " --rate 2");
        ASSERT_TRUE(wait_for_ring(segment));
        ihrs::ipc::ShmRingSubscriber<Pose> sub(segment, 1000ms, ihrs::ipc::Start::Latest);
        Pose p;
        for (ihrs::ipc::Recv r = sub.receive(p, 1s); r != ihrs::ipc::Recv::Disconnected;
             r = sub.receive(p, 1s)) {
            if (r == ihrs::ipc::Recv::Got || r == ihrs::ipc::Recv::Overwritten) {
                seqs.push_back(p.seq);
            }
        }
    }
    const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
    EXPECT_GT(took, 0.3);
    EXPECT_LT(took, 2.5);
    ASSERT_GT(seqs.size(), static_cast<std::size_t>(recorded / 2));
    EXPECT_TRUE(std::is_sorted(seqs.begin(), seqs.end()));
    EXPECT_EQ(std::adjacent_find(seqs.begin(), seqs.end()), seqs.end()); // no repeats
    std::remove(file.c_str());
}

TEST(IhrsToolTest, BagRecordsATopicThatStartsLater) {
    const std::string segment = "/ihrs_test_tool_bag_late_" + std::to_string(::getpid());
    const std::string file = bag_file("late");
    {
        const Background tool("bag record " + file + " /tool/bag_late --for 2");
        std::this_thread::sleep_for(500ms);
        Robot robot(segment, "/tool/bag_late");
        std::this_thread::sleep_for(800ms);
    }
    EXPECT_GT(samples_in(file, "/tool/bag_late"), 50);
    std::remove(file.c_str());
}

TEST(IhrsToolTest, BagPlayRefusesATopicWithALivePublisherAndBadFiles) {
    const std::string segment = "/ihrs_test_tool_bag_live_" + std::to_string(::getpid());
    const std::string file = bag_file("live");
    Robot robot(segment, "/tool/bag_live");
    ASSERT_EQ(run("bag record " + file + " " + segment + " --for 1").status, 0);
    Output out = run("bag play " + file);
    EXPECT_EQ(out.status, 1);
    EXPECT_HAS(out.text, "live publisher");
    EXPECT_HAS(out.text, "/tool/bag_live");
    out = run("bag play " + file + " --rate 0");
    EXPECT_EQ(out.status, 1);
    EXPECT_HAS(out.text, "--rate");
    out = run("bag info /etc/hostname");
    EXPECT_EQ(out.status, 1);
    EXPECT_HAS(out.text, "not an ihrs recording");
    std::remove(file.c_str());
}

TEST(IhrsToolTest, BagPlaySkipsSamplesOfASegmentWhoseSizeChanged) {
    // Not made by record, but a file may say so: /seg first with 8-byte samples, then 16.
    const std::string segment = "/ihrs_test_tool_bag_resize_" + std::to_string(::getpid());
    const std::string file = bag_file("resize");
    {
        ihrs::tools::BagWriter bag(file);
        const auto small = bag.add_topic(8, 4, segment, "/tool/resize", "Small");
        const auto big = bag.add_topic(16, 4, segment, "/tool/resize", "Pose");
        const std::vector<std::byte> eight(8), sixteen(16);
        bag.add_sample(small, 0, eight); // ring of the old size is gone by now
        bag.add_sample(big, 1000, sixteen);
        bag.add_sample(small, 2000, eight);
    }
    const Output out = run("bag play " + file);
    EXPECT_EQ(out.status, 0) << out.text;
    EXPECT_HAS(out.text, "played 1 samples");
    std::remove(file.c_str());
}
