#include <ihrs/core/executor.hpp>
#include <ihrs/core/node.hpp>
#include <ihrs/core/typed.hpp>

#include <gtest/gtest.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <ctime>
#include <functional>
#include <pthread.h>
#include <stdexcept>
#include <thread>
#include <vector>

using namespace ihrs::core;

namespace {

class CounterNode : public Node {
public:
  void on_update(double /*dt*/) override { ++count; }
  std::atomic<int> count{0};
};

} // namespace

TEST(ExecutorTest, CallsNodeUpdateAtRequestedRate) {
  CounterNode node;
  Executor exec;
  exec.add_node(&node);

  std::thread spinner([&] { exec.spin(200.0); });
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  exec.stop();
  spinner.join();

  EXPECT_GE(node.count.load(), 5);
  EXPECT_LE(node.count.load(), 100);
}

TEST(ExecutorTest, StopIsPromptEvenAtLowRates) {
  CounterNode node;
  Executor exec;
  exec.add_node(&node);

  std::thread spinner([&] { exec.spin(1.0); }); // 1 s cycle
  std::this_thread::sleep_for(std::chrono::milliseconds(50));

  const auto t0 = std::chrono::steady_clock::now();
  exec.stop();
  spinner.join();
  const auto elapsed = std::chrono::steady_clock::now() - t0;

  // Without a condition-variable wait, stop() would block for a full
  // 1 s cycle. Prompt interruption must return well under that.
  EXPECT_LT(std::chrono::duration<double>(elapsed).count(), 0.5);
}

TEST(ExecutorTest, IgnoreNullNodes) {
  Executor exec;
  exec.add_node(nullptr); // must not crash

  std::thread spinner([&] { exec.spin(100.0); });
  exec.stop();
  spinner.join();
}

// --- Event-driven dispatch ----------------------------------------------------

namespace {

using namespace std::chrono_literals;

struct Ping {
  int hop;
};

/// Polls `ready` until it holds or `limit` has passed.
template <typename F>
bool within(std::chrono::milliseconds limit, F ready) {
  const auto deadline = std::chrono::steady_clock::now() + limit;
  while (!ready()) {
    if (std::chrono::steady_clock::now() > deadline) {
      return false;
    }
    std::this_thread::sleep_for(1ms);
  }
  return true;
}

} // namespace

TEST(ExecutorTest, DeliversMessagesWithoutWaitingForTheNextCycle) {
  Context ctx;
  auto node = ctx.create_node("n");
  std::atomic<int> received{0};
  auto sub = node.create_subscriber<Ping>("/ping", [&](const Ping&) { ++received; });
  auto pub = node.create_publisher<Ping>("/ping");
  Executor exec(ctx);

  std::thread spinner([&] { exec.spin(0.1); }); // 10 s cycle
  std::this_thread::sleep_for(50ms);            // the first cycle is over
  pub->publish(Ping{0});
  EXPECT_TRUE(within(1000ms, [&] { return received == 1; }));
  exec.stop();
  spinner.join();
}

TEST(ExecutorTest, MessagesPublishedByCallbacksDoNotWaitEither) {
  Context ctx;
  auto node = ctx.create_node("n");
  auto pub = node.create_publisher<Ping>("/ping");
  std::atomic<int> last{0};
  auto sub = node.create_subscriber<Ping>("/ping", [&](const Ping& p) {
    last = p.hop;
    if (p.hop < 5) {
      pub->publish(Ping{p.hop + 1});
    }
  });
  Executor exec(ctx);

  std::thread spinner([&] { exec.spin(0.1); });
  std::this_thread::sleep_for(50ms);
  pub->publish(Ping{1});
  EXPECT_TRUE(within(1000ms, [&] { return last == 5; }));
  exec.stop();
  spinner.join();
}

// A callback that keeps publishing never lets the queue run empty.
TEST(ExecutorTest, EndlessMessagesChangeNeitherUpdateNorTimerRate) {
  Context ctx;
  auto handle = ctx.create_node("n");
  auto pub = handle.create_publisher<Ping>("/ping");
  std::atomic<int> messages{0};
  auto sub = handle.create_subscriber<Ping>("/ping", [&](const Ping& p) {
    ++messages;
    pub->publish(p);
  });
  CounterNode node;
  Executor exec(ctx);
  exec.add_node(&node);
  std::atomic<int> fired{0};
  (void)exec.add_timer(1ms, [&] { ++fired; });

  pub->publish(Ping{0});
  const auto t0 = std::chrono::steady_clock::now();
  std::thread spinner([&] { exec.spin(100.0); });
  std::this_thread::sleep_for(300ms);
  exec.stop(); // must get through although work is always pending
  spinner.join();
  const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - t0;

  const int most = static_cast<int>(elapsed.count() * 100.0) + 1;
  EXPECT_GE(node.count.load(), 5);
  EXPECT_LE(node.count.load(), most);
  EXPECT_GE(fired.load(), 5);
  EXPECT_LE(fired.load(), static_cast<int>(elapsed.count() * 1000.0) + 1);
  EXPECT_GT(messages.load(), 10 * node.count.load());
}

TEST(ExecutorTest, IdleExecutorSleeps) {
  Context ctx;
  Executor exec(ctx);
  timespec used{};
  std::thread spinner([&] {
    exec.spin(1.0);
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &used);
  });
  std::this_thread::sleep_for(300ms);
  exec.stop();
  spinner.join();
  EXPECT_EQ(used.tv_sec, 0);
  EXPECT_LT(used.tv_nsec, 100'000'000);
}

// Regression: the next cycle was planned from the late wake-up, so every delay
// was kept for good and spin(200) ran at about 196 Hz.
TEST(ExecutorTest, LateCyclesDoNotLowerTheRate) {
  Context ctx;
  auto handle = ctx.create_node("n");
  auto pub = handle.create_publisher<Ping>("/ping");
  auto sub = handle.create_subscriber<Ping>(
      "/ping", [](const Ping&) { std::this_thread::sleep_for(36ms); });
  std::atomic<int> cycles{0};
  std::atomic<int> fired{0};

  struct Node20ms : Node {
    std::function<void()> update;
    void on_update(double) override { update(); }
  } node;
  node.update = [&] {
    if (cycles++ % 2 == 0) {
      pub->publish(Ping{0}); // makes the next 20 ms cycle start 16 ms late
    }
  };
  Executor exec(ctx);
  exec.add_node(&node);
  (void)exec.add_timer(20ms, [&] { ++fired; });

  std::thread spinner([&] { exec.spin(50.0); });
  std::this_thread::sleep_for(1000ms);
  exec.stop();
  spinner.join();
  EXPECT_GE(cycles.load(), 43); // 50 expected; 36 with the bug
  EXPECT_GE(fired.load(), 43);
}

TEST(ExecutorTest, DoesNotRushToCatchUpAfterALongStall) {
  using clock = std::chrono::steady_clock;
  std::vector<clock::time_point> updates;
  struct Recorder : Node {
    std::vector<clock::time_point>* out = nullptr;
    void on_update(double) override {
      out->push_back(clock::now());
      if (out->size() == 1) {
        std::this_thread::sleep_for(300ms);
      }
    }
  } node;
  node.out = &updates;
  Executor exec;
  exec.add_node(&node);
  std::thread spinner([&] { exec.spin(100.0); });
  std::this_thread::sleep_for(500ms);
  exec.stop();
  spinner.join();

  ASSERT_GE(updates.size(), 3u);
  const auto soon = std::count_if(updates.begin() + 1, updates.end(),
                                  [&](auto t) { return t < updates[1] + 50ms; });
  EXPECT_LE(soon, 7); // one every 10 ms, plus one at once; 30 were missed
}

TEST(ExecutorTest, TimersDoNotWaitForTheNextCycle) {
  Executor exec;
  std::atomic<int> fired{0};
  (void)exec.add_timer(10ms, [&] { ++fired; });
  std::thread spinner([&] { exec.spin(0.1); }); // 10 s cycle
  EXPECT_TRUE(within(2000ms, [&] { return fired >= 10; }));
  exec.stop();
  spinner.join();
}

TEST(ExecutorTest, TimerAddedWhileTheExecutorSleepsIsNoticed) {
  Executor exec;
  std::atomic<bool> fired{false};
  std::thread spinner([&] { exec.spin(0.1); });
  std::this_thread::sleep_for(50ms); // asleep until the next cycle
  (void)exec.add_timer(10ms, [&] { fired = true; });
  EXPECT_TRUE(within(1000ms, [&] { return fired.load(); }));
  exec.stop();
  spinner.join();
}

TEST(ExecutorTest, RejectsTimersWithoutAPeriod) {
  Executor exec;
  EXPECT_THROW((void)exec.add_timer(0ms, [] {}), std::invalid_argument);
  EXPECT_THROW((void)exec.add_timer(-1ms, [] {}), std::invalid_argument);
}

namespace {
std::atomic<Executor*> g_signalled{nullptr};
std::atomic<int> g_handled{0};
} // namespace

// Regression: stop() locked the broker's mutex. A signal handler calling it
// on a thread that was inside publish() waited for that thread, so for itself.
TEST(ExecutorTest, StopMayBeCalledFromASignalHandler) {
  Context ctx;
  auto node = ctx.create_node("n");
  auto sub = node.create_subscriber<Ping>("/ping", [](const Ping&) {});
  Executor exec(ctx);
  g_signalled = &exec;
  g_handled = 0;
  struct sigaction action {};
  struct sigaction before {};
  action.sa_handler = [](int) {
    g_signalled.load()->stop();
    ++g_handled;
  };
  ASSERT_EQ(::sigaction(SIGUSR1, &action, &before), 0);

  std::atomic<bool> done{false};
  std::thread publisher([&] {
    auto pub = node.create_publisher<Ping>("/ping");
    while (!done) {
      pub->publish(Ping{0});
    }
  });
  std::thread spinner([&] { exec.spin(0.1); });
  for (int i = 0; i < 300; ++i) {
    ::pthread_kill(publisher.native_handle(), SIGUSR1);
    std::this_thread::sleep_for(100us);
  }
  EXPECT_TRUE(within(2000ms, [] { return g_handled > 0; }));
  spinner.join();
  done = true;
  publisher.join();
  ::sigaction(SIGUSR1, &before, nullptr);
}
