// Runs the `ihrs` program itself. IHRS_TOOL is its path, set by CMake.
#include <ihrs/ipc/shm_ring.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <sstream>
#include <string>
#include <sys/wait.h>
#include <thread>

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
