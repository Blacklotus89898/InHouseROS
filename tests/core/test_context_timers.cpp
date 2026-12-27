#include <ihrs/core/context.hpp>
#include <ihrs/core/executor.hpp>
#include <ihrs/core/typed.hpp>

#include <gtest/gtest.h>
#include <atomic>
#include <chrono>
#include <thread>

using namespace ihrs::core;

TEST(ContextTest, LocalContextIsIsolatedFromGlobal) {
  Context local;
  const auto local_node = local.create_node("local");
  const auto global_node = Context::global().create_node("global");
  int local_calls = 0;
  int global_calls = 0;

  const auto local_sub = local_node.create_subscriber<int>("/iso", [&](const int&) { ++local_calls; });
  const auto global_sub =
      global_node.create_subscriber<int>("/iso", [&](const int&) { ++global_calls; });

  local_node.create_publisher<int>("/iso")->publish(1);
  local.broker().spin_once();
  Context::global().broker().spin_once();
  EXPECT_EQ(local_calls, 1);
  EXPECT_EQ(global_calls, 0);

  global_node.create_publisher<int>("/iso")->publish(1);
  local.broker().spin_once();
  Context::global().broker().spin_once();
  EXPECT_EQ(local_calls, 1);
  EXPECT_EQ(global_calls, 1);
}

TEST(ContextTest, ExecutorUsesContextBroker) {
  Context local;
  const auto node = local.create_node("n");
  int received = 0;
  const auto sub = node.create_subscriber<int>("/ctx", [&](const int&) { ++received; });

  Executor exec(local);
  node.create_publisher<int>("/ctx")->publish(1);

  std::thread spinner([&] { exec.spin(200.0); });
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  exec.stop();
  spinner.join();

  EXPECT_EQ(received, 1);
}

TEST(ExecutorTimerTest, FiresPeriodically) {
  Context local;
  Executor exec(local);
  std::atomic<int> ticks{0};

  const auto timer_id [[maybe_unused]] =
      exec.add_timer(std::chrono::duration<double>(0.02), [&] { ++ticks; }); // 50 Hz

  std::thread spinner([&] { exec.spin(200.0); });
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  exec.stop();
  spinner.join();

  EXPECT_GE(ticks.load(), 3);
  EXPECT_LE(ticks.load(), 15);
}

TEST(ExecutorTimerTest, CancelStopsFiring) {
  Context local;
  Executor exec(local);
  std::atomic<int> ticks{0};

  const auto id = exec.add_timer(std::chrono::duration<double>(0.02), [&] { ++ticks; });

  std::thread spinner([&] { exec.spin(200.0); });
  std::this_thread::sleep_for(std::chrono::milliseconds(80));
  exec.cancel_timer(id);
  const int at_cancel = ticks.load();
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  exec.stop();
  spinner.join();

  EXPECT_GE(at_cancel, 1);
  EXPECT_LE(ticks.load(), at_cancel + 2); // at most one in-flight tick after cancel
}

// Regression: add_timer() from inside a timer callback is documented as safe;
// it must not invalidate the timer list being iterated.
TEST(ExecutorTimerTest, AddTimerFromInsideTimerCallback) {
  Context local;
  Executor exec(local);
  int outer_fires = 0;
  std::atomic<int> inner_fires{0};

  (void)exec.add_timer(std::chrono::milliseconds(1), [&] {
    if (outer_fires++ < 3) {
      for (int i = 0; i < 16; ++i) { // force vector reallocation
        (void)exec.add_timer(std::chrono::milliseconds(1), [&] { ++inner_fires; });
      }
    }
  });

  std::thread spinner([&] { exec.spin(500.0); });
  std::this_thread::sleep_for(std::chrono::milliseconds(60));
  exec.stop();
  spinner.join();

  EXPECT_GE(outer_fires, 3);
  EXPECT_GT(inner_fires.load(), 0);
}
