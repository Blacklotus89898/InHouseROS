#include "ihrs/algo/decision/fsm/state_machine.hpp"

#include <ihrs/core/log.hpp>

#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <vector>

using namespace ihrs; // not `namespace log = ...`: ::log from <cmath> would clash

namespace {

struct Idle : algo::decision::State {
    std::string update(double) override { return ""; }
};

/// Collects log records while it lives.
class Collect {
public:
    Collect() {
        core::log::set_sink([this](const core::log::Record& r) {
            got.emplace_back(r.level, std::string(r.text));
        });
    }
    ~Collect() {
        core::log::set_sink({});
        core::log::set_level(core::log::Level::info);
    }
    std::vector<std::pair<core::log::Level, std::string>> got;
};

} // namespace

TEST(StateMachine, UnknownStateIsAnError) {
    Collect c;
    algo::decision::StateMachine fsm;
    fsm.changeState("nope");
    ASSERT_EQ(c.got.size(), 1U);
    EXPECT_EQ(c.got[0].first, core::log::Level::error);
    EXPECT_NE(c.got[0].second.find("nope"), std::string::npos) << c.got[0].second;
    EXPECT_EQ(fsm.getCurrentStateName(), "");
}

TEST(StateMachine, EnteringIsDebug) {
    Collect c;
    algo::decision::StateMachine fsm;
    fsm.addState("idle", std::make_shared<Idle>());
    fsm.changeState("idle");
    EXPECT_TRUE(c.got.empty());
    core::log::set_level(core::log::Level::debug);
    fsm.changeState("idle");
    ASSERT_EQ(c.got.size(), 1U);
    EXPECT_EQ(c.got[0].first, core::log::Level::debug);
    EXPECT_NE(c.got[0].second.find("entering idle"), std::string::npos) << c.got[0].second;
}
