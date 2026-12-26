#include "ihrs/core/log.hpp"

#include <gtest/gtest.h>

#include <cstdio>
#include <ctime>
#include <regex>
#include <sstream>
#include <string>
#include <vector>

using namespace ihrs::core; // not `namespace log = ...`: ::log from <cmath> would clash

namespace {

struct Got {
    log::Level level;
    std::string name;
    std::string text;
};

/// Collects the records while it lives; then restores the level and stderr.
class Collect {
public:
    Collect() {
        log::set_sink([this](const log::Record& r) {
            got.push_back({r.level, std::string(r.name), std::string(r.text)});
        });
    }
    ~Collect() {
        log::set_sink({});
        log::set_level(log::Level::info);
    }
    std::vector<Got> got;
};

/// Runs log_writer with a command and environment settings, returns stdout and stderr.
std::string run_writer(const std::string& env, const std::string& command) {
    const std::string line = env + " " + LOG_WRITER + " " + command + " 2>&1";
    FILE* pipe = ::popen(line.c_str(), "r");
    if (pipe == nullptr) {
        return {};
    }
    std::string out;
    char buffer[4096];
    std::size_t n;
    while ((n = std::fread(buffer, 1, sizeof(buffer), pipe)) > 0) {
        out.append(buffer, n);
    }
    ::pclose(pipe);
    return out;
}

std::vector<std::string> lines_of(const std::string& text) {
    std::vector<std::string> lines;
    std::istringstream in(text);
    for (std::string line; std::getline(in, line);) {
        lines.push_back(line);
    }
    return lines;
}

const std::string kTime = R"(\d\d:\d\d:\d\d\.\d{3})";

} // namespace

TEST(Log, ParsesLevels) {
    EXPECT_EQ(log::parse_level("debug"), log::Level::debug);
    EXPECT_EQ(log::parse_level("info"), log::Level::info);
    EXPECT_EQ(log::parse_level("warn"), log::Level::warn);
    EXPECT_EQ(log::parse_level("error"), log::Level::error);
    EXPECT_EQ(log::parse_level("off"), log::Level::off);
    EXPECT_FALSE(log::parse_level("loud").has_value());
    EXPECT_FALSE(log::parse_level("").has_value());
}

TEST(Log, FormatsALine) {
    std::tm when{};
    when.tm_year = 2026 - 1900;
    when.tm_mon = 11;
    when.tm_mday = 26;
    when.tm_hour = 4;
    when.tm_min = 12;
    when.tm_sec = 3;
    when.tm_isdst = -1;
    const auto time =
        std::chrono::system_clock::from_time_t(std::mktime(&when)) + std::chrono::milliseconds(120);
    EXPECT_EQ(log::format_line({log::Level::info, "sim3d", time, "speed x8"}),
              "[sim3d] 04:12:03.120 info  speed x8\n");
    EXPECT_EQ(log::format_line({log::Level::error, "a", time, "b"}), "[a] 04:12:03.120 error b\n");
    EXPECT_EQ(log::format_line({log::Level::debug, "a", time, "b"}), "[a] 04:12:03.120 debug b\n");
}

TEST(Log, SinkGetsRecordsAtOrAboveTheLevel) {
    Collect c;
    log::set_level(log::Level::warn);
    EXPECT_FALSE(log::enabled(log::Level::info));
    EXPECT_TRUE(log::enabled(log::Level::warn));
    log::info("dropped");
    log::warn("x=%d", 3);
    log::error("bad %s", "thing");
    ASSERT_EQ(c.got.size(), 2u);
    EXPECT_EQ(c.got[0].level, log::Level::warn);
    EXPECT_EQ(c.got[0].text, "x=3");
    EXPECT_EQ(c.got[1].level, log::Level::error);
    EXPECT_EQ(c.got[1].text, "bad thing");
}

TEST(Log, OffDropsEverything) {
    Collect c;
    log::set_level(log::Level::off);
    log::error("dropped");
    EXPECT_TRUE(c.got.empty());
}

TEST(Log, LongMessagesAreCut) {
    Collect c;
    const std::string big(10000, 'x');
    log::info("%s", big.c_str());
    ASSERT_EQ(c.got.size(), 1u);
    EXPECT_LE(c.got[0].text.size(), 4096u);
    EXPECT_GT(c.got[0].text.size(), 4000u);
    EXPECT_EQ(c.got[0].text.substr(c.got[0].text.size() - 3), "...");
}

TEST(Log, SinkMayLog) {
    std::vector<std::string> got;
    bool inside = false;
    log::set_sink([&](const log::Record& r) {
        got.emplace_back(r.text);
        if (!inside) {
            inside = true;
            log::info("from the sink");
        }
    });
    log::info("first");
    log::set_sink({});
    EXPECT_EQ(got, (std::vector<std::string>{"first", "from the sink"}));
}

TEST(Log, SetNameNamesTheRecords) {
    Collect c;
    log::set_name("tester");
    log::info("hi");
    ASSERT_EQ(c.got.size(), 1u);
    EXPECT_EQ(c.got[0].name, "tester");
}

TEST(Log, WritesToStderrWithTheProgramName) {
    const std::vector<std::string> lines = lines_of(run_writer("", "lines"));
    ASSERT_EQ(lines.size(), 3u) << run_writer("", "lines");
    EXPECT_TRUE(std::regex_match(lines[0], std::regex(R"(\[log_writer\] )" + kTime + " info  one")))
        << lines[0];
    EXPECT_TRUE(
        std::regex_match(lines[1], std::regex(R"(\[log_writer\] )" + kTime + " warn  two")));
    EXPECT_TRUE(std::regex_match(lines[2], std::regex(R"(\[log_writer\] )" + kTime + " error 3")));
}

TEST(Log, IhrsLogChoosesTheLevel) {
    EXPECT_EQ(lines_of(run_writer("IHRS_LOG=debug", "lines")).size(), 4u);
    EXPECT_EQ(lines_of(run_writer("IHRS_LOG=error", "lines")).size(), 1u);
    EXPECT_TRUE(run_writer("IHRS_LOG=off", "lines").empty());
    const std::vector<std::string> lines = lines_of(run_writer("IHRS_LOG=loud", "lines"));
    ASSERT_EQ(lines.size(), 4u);
    EXPECT_NE(lines[0].find(" warn "), std::string::npos) << lines[0];
    EXPECT_NE(lines[0].find("'loud'"), std::string::npos) << lines[0];
    EXPECT_NE(lines[1].find(" info  one"), std::string::npos);
}

TEST(Log, IhrsNodeNamesTheProgram) {
    const std::string out = run_writer("IHRS_NODE=astar", "lines");
    EXPECT_EQ(out.rfind("[astar] ", 0), 0u) << out;
}

TEST(Log, WorksAfterMain) {
    const std::vector<std::string> lines = lines_of(run_writer("", "exit"));
    ASSERT_EQ(lines.size(), 2u) << run_writer("", "exit");
    EXPECT_EQ(lines[1].rfind("[a name too long to be stored inside the string] ", 0), 0u)
        << lines[1];
    EXPECT_NE(lines[1].find("after main"), std::string::npos);
}

TEST(Log, LinesFromThreadsStayWhole) {
    const std::vector<std::string> lines = lines_of(run_writer("", "threads"));
    EXPECT_EQ(lines.size(), 1600u);
    const std::regex whole(R"(\[log_writer\] )" + kTime + R"( info  t\d n\d+)");
    for (const std::string& line : lines) {
        ASSERT_TRUE(std::regex_match(line, whole)) << line;
    }
}
