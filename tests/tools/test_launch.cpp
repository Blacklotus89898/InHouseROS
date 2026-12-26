// The launch file parser and the restart rules of `ihrs launch`.
#include "launch.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <map>
#include <string>
#include <vector>

using namespace std::chrono_literals;
using ihrs::tools::LaunchError;
using ihrs::tools::LaunchSpec;
using ihrs::tools::parse_launch;
using ihrs::tools::Restart;

namespace {

LaunchSpec parse(std::string_view text, const std::map<std::string, std::string>& overrides = {}) {
    return parse_launch(text, "f.launch", "/r", overrides);
}

std::string error_of(std::string_view text,
                     const std::map<std::string, std::string>& overrides = {}) {
    try {
        parse(text, overrides);
    } catch (const LaunchError& e) {
        return e.what();
    }
    return "no error";
}

using Words = std::vector<std::string>;

} // namespace

TEST(LaunchFile, ReadsProgramsInOrder) {
    const LaunchSpec spec = parse("[a]\nrun = prog_a --x 1\n[b]\nrun = prog_b\n");
    ASSERT_EQ(spec.programs.size(), 2u);
    EXPECT_EQ(spec.programs[0].name, "a");
    EXPECT_EQ(spec.programs[0].argv, (Words{"prog_a", "--x", "1"}));
    EXPECT_EQ(spec.programs[0].restart, Restart::OnFailure);
    EXPECT_EQ(spec.programs[0].tries, 5);
    EXPECT_EQ(spec.programs[1].name, "b");
    EXPECT_EQ(spec.programs[1].argv, (Words{"prog_b"}));
}

TEST(LaunchFile, DefaultsApplyUnlessAProgramSaysOtherwise) {
    const LaunchSpec spec = parse("[defaults]\nrestart = always\ntries = 2\n"
                                  "[a]\nrun = a\n[b]\nrun = b\nrestart = never\n");
    EXPECT_EQ(spec.programs[0].restart, Restart::Always);
    EXPECT_EQ(spec.programs[0].tries, 2);
    EXPECT_EQ(spec.programs[1].restart, Restart::Never);
}

TEST(LaunchFile, ValuesAndOverrides) {
    const char* text = "[set]\nmap = sensors\nrocks = ${map}\nview =\n"
                       "[s]\nrun = sim ${view} --source ${rocks}\n";
    EXPECT_EQ(parse(text).programs[0].argv, (Words{"sim", "--source", "sensors"}));
    EXPECT_EQ(parse(text, {{"map", "truth"}, {"view", "--view"}}).programs[0].argv,
              (Words{"sim", "--view", "--source", "truth"}));
}

TEST(LaunchFile, AfterWatchRequiredOptional) {
    const LaunchSpec spec = parse("[a]\nrun = a\nafter = /odom\nwatch = /odom 2s\n"
                                  "required = true\noptional = true\n"
                                  "[b]\nrun = b\nwatch = /x 500ms\n");
    const auto& a = spec.programs[0];
    EXPECT_EQ(a.after, "/odom");
    ASSERT_TRUE(a.watch);
    EXPECT_EQ(a.watch->topic, "/odom");
    EXPECT_EQ(a.watch->limit, 2000ms);
    EXPECT_TRUE(a.required);
    EXPECT_TRUE(a.optional);
    EXPECT_EQ(spec.programs[1].watch->limit, 500ms);
    EXPECT_FALSE(spec.programs[1].required);
    EXPECT_FALSE(spec.programs[1].after);
}

TEST(LaunchFile, PathIsRelativeToTheFile) {
    EXPECT_EQ(parse("[defaults]\npath = build\n[a]\nrun = a\n").path_dir, "/r/build");
    EXPECT_EQ(parse("[a]\nrun = a\n").path_dir, "/r");
}

TEST(LaunchFile, CommentsAndBlankLines) {
    const LaunchSpec spec = parse("# a robot\n\n[a]   # first\nrun = a --b  # note\n\n");
    ASSERT_EQ(spec.programs.size(), 1u);
    EXPECT_EQ(spec.programs[0].argv, (Words{"a", "--b"}));
    EXPECT_EQ(spec.programs[0].line, 3);
}

TEST(LaunchFile, ErrorsNameTheLine) {
    EXPECT_NE(error_of("[a]\nrnu = a\n").find("f.launch:2: unknown key 'rnu'"),
              std::string::npos);
    EXPECT_NE(error_of("[a]\n").find("f.launch:1: [a] has no run"), std::string::npos);
    EXPECT_NE(error_of("[a]\nrun = a ${nope}\n").find("f.launch:2: ${nope} is not set"),
              std::string::npos);
    EXPECT_NE(error_of("[a]\nrun = a\nrestart = sometimes\n")
                  .find("restart must be always, on-failure or never"),
              std::string::npos);
    EXPECT_NE(error_of("[a]\nrun = a\nwatch = /odom\n").find("watch must be '<topic> <time>'"),
              std::string::npos);
    EXPECT_NE(error_of("[a]\nrun = a\n[a]\nrun = b\n").find("duplicate section [a]"),
              std::string::npos);
    EXPECT_NE(error_of("run = a\n").find("f.launch:1: expected [section]"), std::string::npos);
    EXPECT_NE(error_of("[set]\nmap = x\n[a]\nrun = a\n", {{"map2", "y"}})
                  .find("map2 is not in [set]"),
              std::string::npos);
}
