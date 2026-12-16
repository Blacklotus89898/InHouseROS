#include <ihrs/core/context.hpp>
#include <ihrs/core/event_source.hpp>
#include <ihrs/core/executor.hpp>
#include <ihrs/core/node.hpp>

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <ctime>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

using namespace ihrs::core;
using namespace std::chrono_literals;

namespace {

using Clock = std::chrono::steady_clock;

/// Stands in for shared memory: signal() changes the word, as another process
/// would, and wakes whoever sleeps on it.
class FakeSource : public EventSource {
public:
  Watch watch() override {
    std::lock_guard<std::mutex> lock(mutex_);
    Watch w;
    w.word = word_;
    w.seen = word_->load(std::memory_order_acquire);
    w.ready = always_ready || w.seen != handled_;
    w.check_at = check_at;
    return w;
  }

  void dispatch() override {
    std::lock_guard<std::mutex> lock(mutex_);
    handled_ = word_->load(std::memory_order_acquire);
    thread = std::this_thread::get_id();
    ++dispatched;
    if (Clock::now() >= check_at) {
      check_at = Clock::time_point::max();
      ++checks;
    }
  }

  void signal() {
    word_->fetch_add(1, std::memory_order_release);
    detail::futex_wake_shared(*word_);
  }

  // Set before the executor starts.
  bool always_ready = false;
  Clock::time_point check_at = Clock::time_point::max();

  std::atomic<int> dispatched{0};
  std::atomic<int> checks{0};
  std::atomic<std::thread::id> thread{};

private:
  std::mutex mutex_;
  std::shared_ptr<std::atomic<std::uint32_t>> word_ =
      std::make_shared<std::atomic<std::uint32_t>>(0);
  std::uint32_t handled_ = 0;
};

class CountingNode : public Node {
public:
  void on_update(double) override { ++count; }
  std::atomic<int> count{0};
};

template <typename F>
bool within(std::chrono::milliseconds limit, F ready) {
  const auto deadline = Clock::now() + limit;
  while (!ready()) {
    if (Clock::now() > deadline) {
      return false;
    }
    std::this_thread::sleep_for(1ms);
  }
  return true;
}

struct Spinner {
  Spinner(Context& ctx, double hz) : exec(ctx), thread([this, hz] { exec.spin(hz); }) {}
  ~Spinner() {
    exec.stop();
    thread.join();
  }
  Executor exec;
  std::thread thread;
};

} // namespace

TEST(EventSourceTest, SignalWakesTheExecutorAndRunsOnItsThread) {
  Context ctx;
  auto source = std::make_shared<FakeSource>();
  ctx.broker().add_source(source);
  Spinner spinner(ctx, 0.1); // 10 s cycle
  std::this_thread::sleep_for(50ms);

  for (int i = 0; i < 5; ++i) {
    const int before = source->dispatched;
    source->signal();
    ASSERT_TRUE(within(1000ms, [&] { return source->dispatched > before; })) << "signal " << i;
  }
  EXPECT_EQ(source->thread.load(), spinner.thread.get_id());
  ctx.broker().remove_source(source);
}

TEST(EventSourceTest, AnyOfSeveralSourcesWakesTheExecutor) {
  Context ctx;
  std::vector<std::shared_ptr<FakeSource>> sources;
  for (int i = 0; i < 5; ++i) {
    sources.push_back(std::make_shared<FakeSource>());
    ctx.broker().add_source(sources.back());
  }
  Spinner spinner(ctx, 0.1);
  std::this_thread::sleep_for(50ms);
  for (auto& source : sources) {
    const int before = source->dispatched;
    source->signal();
    EXPECT_TRUE(within(1000ms, [&] { return source->dispatched > before; }));
  }
}

TEST(EventSourceTest, MessagesStillWakeAnExecutorThatHasSources) {
  Context ctx;
  auto source = std::make_shared<FakeSource>();
  ctx.broker().add_source(source);
  std::atomic<bool> got{false};
  (void)ctx.broker().subscribe("t", [&](MessagePtr) { got = true; });
  Spinner spinner(ctx, 0.1);
  std::this_thread::sleep_for(50ms);
  ctx.broker().publish("t", std::make_shared<Message>());
  EXPECT_TRUE(within(1000ms, [&] { return got.load(); }));
}

TEST(EventSourceTest, SourceAddedWhileTheExecutorSleepsIsServed) {
  Context ctx;
  Spinner spinner(ctx, 0.1);
  std::this_thread::sleep_for(50ms);
  auto source = std::make_shared<FakeSource>();
  ctx.broker().add_source(source);
  source->signal();
  EXPECT_TRUE(within(1000ms, [&] { return source->dispatched > 0; }));
}

TEST(EventSourceTest, IsDispatchedWhenItsCheckTimeComes) {
  Context ctx;
  auto source = std::make_shared<FakeSource>();
  source->check_at = Clock::now() + 100ms;
  ctx.broker().add_source(source);
  Spinner spinner(ctx, 0.1);
  EXPECT_TRUE(within(1000ms, [&] { return source->checks == 1; }));
}

TEST(EventSourceTest, RemovedSourceIsReleasedAndNotDispatched) {
  Context ctx;
  auto source = std::make_shared<FakeSource>();
  ctx.broker().add_source(source);
  Spinner spinner(ctx, 0.1);
  std::this_thread::sleep_for(50ms);

  ctx.broker().remove_source(source);
  EXPECT_TRUE(within(1000ms, [&] { return source.use_count() == 1; }));
  const int before = source->dispatched;
  source->signal();
  std::this_thread::sleep_for(50ms);
  EXPECT_EQ(source->dispatched, before);
}

// One with work left is served again at once, but not only it.
TEST(EventSourceTest, BusySourceHoldsUpNeitherCyclesNorStop) {
  Context ctx;
  auto source = std::make_shared<FakeSource>();
  source->always_ready = true;
  ctx.broker().add_source(source);
  CountingNode node;
  {
    Executor exec(ctx);
    exec.add_node(&node);
    std::thread thread([&] { exec.spin(100.0); });
    std::this_thread::sleep_for(200ms);
    exec.stop();
    thread.join();
  }
  EXPECT_GE(node.count.load(), 5);
  EXPECT_LE(node.count.load(), 40);
  EXPECT_GT(source->dispatched.load(), 10 * node.count.load());
}

TEST(EventSourceTest, QuietSourceLetsTheExecutorSleep) {
  Context ctx;
  auto source = std::make_shared<FakeSource>();
  ctx.broker().add_source(source);
  source->signal();
  Executor exec(ctx);
  timespec used{};
  std::thread thread([&] {
    exec.spin(1.0);
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &used);
  });
  std::this_thread::sleep_for(300ms);
  exec.stop();
  thread.join();
  EXPECT_LT(used.tv_sec * 1'000'000'000 + used.tv_nsec, 100'000'000);
}
