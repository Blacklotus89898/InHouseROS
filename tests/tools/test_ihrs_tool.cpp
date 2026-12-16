// Runs the `ihrs` program itself. IHRS_TOOL is its path, set by CMake.
#include <ihrs/ipc/shm_ring.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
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
