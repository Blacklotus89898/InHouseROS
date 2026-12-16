#include "ihrs/core/broker.hpp"

#include "ihrs/core/context.hpp"

#include <algorithm>
#include <array>
#include <thread>

namespace ihrs::core {

Broker& Broker::instance() {
    return Context::global().broker();
}

/// Sleeps on one source and wakes the executor when it changes.
class Broker::Relay {
public:
  Relay(Broker& broker, std::shared_ptr<EventSource> source)
      : broker_(broker), source_(std::move(source)), thread_([this] { run(); }) {}

  ~Relay() {
    running_.store(false, std::memory_order_relaxed);
    thread_.join();
  }

  Relay(const Relay&) = delete;
  Relay& operator=(const Relay&) = delete;

private:
  static constexpr std::chrono::milliseconds kSlice{20}; // bounds shutdown time

  void run() {
    std::shared_ptr<const std::atomic<std::uint32_t>> last_word;
    std::uint32_t last_seen = 0;
    while (running_.load(std::memory_order_relaxed)) {
      const EventSource::Watch watch = source_->watch();
      if (watch.word == nullptr) {
        std::this_thread::sleep_for(kSlice);
        continue;
      }
      if (watch.word != last_word || watch.seen != last_seen) {
        last_word = watch.word;
        last_seen = watch.seen;
        broker_.wake_waiters();
      }
      const detail::FutexWait wait{watch.word.get(), watch.seen};
      detail::futex_wait_any({&wait, 1}, std::chrono::steady_clock::now() + kSlice);
    }
  }

  Broker& broker_;
  std::shared_ptr<EventSource> source_;
  std::atomic<bool> running_{true};
  std::thread thread_; // last: uses everything above
};

Broker::Broker() : sources_(std::make_shared<SourceList>()) {}

Broker::~Broker() = default;

Broker::Token Broker::subscribe(const std::string& topic, Callback cb) {
  return add_subscription(topic, std::move(cb), false);
}

Broker::Token Broker::subscribe_direct(const std::string& topic, Callback cb) {
  return add_subscription(topic, std::move(cb), true);
}

Broker::Token Broker::add_subscription(const std::string& topic, Callback cb, bool direct) {
  std::lock_guard<std::mutex> lock(mutex_);
  const Token token = next_token_++;
  subscribers_[topic].push_back(std::make_shared<Subscription>(token, std::move(cb), direct));
  return token;
}

void Broker::unsubscribe(const std::string& topic, Token token) {
  if (token == kInvalidToken) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  const auto topic_it = subscribers_.find(topic);
  if (topic_it == subscribers_.end()) {
    return;
  }
  auto& subs = topic_it->second;
  std::erase_if(subs, [token](const SubscriptionPtr& s) {
    if (s->id != token) {
      return false;
    }
    s->alive.store(false, std::memory_order_release); // cancels queued tasks
    return true;
  });
  if (subs.empty()) {
    subscribers_.erase(topic_it);
  }
}

void Broker::publish(const std::string& topic, MessagePtr msg) {
  if (msg == nullptr) {
    return;
  }
  std::vector<SubscriptionPtr> direct;
  bool queued = false;
  bool wake = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = subscribers_.find(topic);
    if (it == subscribers_.end()) {
      return;
    }
    for (const auto& sub : it->second) {
      if (sub->direct) {
        direct.push_back(sub);
        continue;
      }
      queued = true;
      queue_.push_back(Task{sub, msg}); // shared entry: no callback copy
      if (queue_.size() > max_pending_) {
        queue_.pop_front(); // drop oldest: never block the publisher
        ++dropped_;
      }
    }
    if (queued) {
      wake_word_.fetch_add(1, std::memory_order_release);
      wake = sleepers_ > 0;
    }
  }
  if (wake) {
    detail::futex_wake_shared(wake_word_);
  }
  for (const SubscriptionPtr& sub : direct) {
    if (sub->alive.load(std::memory_order_acquire)) {
      sub->cb(msg);
    }
  }
}

void Broker::add_source(std::shared_ptr<EventSource> source) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto next = std::make_shared<SourceList>(*sources_);
    next->push_back(source);
    sources_ = std::move(next);
    // One slot of futex_wait_any() is for wake_word_.
    if (!detail::futex_waitv_supported() || sources_->size() >= detail::kMaxFutexWaits) {
      EventSource* const key = source.get();
      relays_.try_emplace(key, std::make_unique<Relay>(*this, std::move(source)));
    }
  }
  wake_waiters(); // a sleeping executor does not know this source yet
}

void Broker::remove_source(const std::shared_ptr<EventSource>& source) {
  std::unique_ptr<Relay> relay; // joins its thread after the lock is released
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto next = std::make_shared<SourceList>(*sources_);
    std::erase(*next, source);
    sources_ = std::move(next);
    if (const auto it = relays_.find(source.get()); it != relays_.end()) {
      relay = std::move(it->second);
      relays_.erase(it);
    }
  }
  wake_waiters(); // a sleeping executor still holds the old list
}

void Broker::wait_for_work(std::chrono::steady_clock::time_point deadline,
                           const std::atomic<bool>& running) {
  // wake_word_ is read before anything is checked, and every later change to
  // what is checked also changes it, so the wait below cannot miss one.
  std::shared_ptr<const SourceList> sources;
  std::vector<EventSource::Watch> watches; // keeps the words alive while asleep
  std::array<detail::FutexWait, detail::kMaxFutexWaits> waits;
  std::size_t count = 1;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!queue_.empty() || !running.load(std::memory_order_relaxed)) {
      return;
    }
    waits[0] = {&wake_word_, wake_word_.load(std::memory_order_relaxed)};
    sources = sources_;
    ++sleepers_;
  }
  bool ready = false;
  if (!sources->empty()) {
    watches.reserve(sources->size());
    for (const auto& source : *sources) {
      const EventSource::Watch& watch = watches.emplace_back(source->watch());
      ready = ready || watch.ready;
      deadline = std::min(deadline, watch.check_at);
      // Sources beyond the limit, or all of them on old kernels, have a Relay.
      if (watch.word != nullptr && count < waits.size() && detail::futex_waitv_supported()) {
        waits[count++] = {watch.word.get(), watch.seen};
      }
    }
  }
  if (!ready) {
    detail::futex_wait_any({waits.data(), count}, deadline);
  }
  std::lock_guard<std::mutex> lock(mutex_);
  --sleepers_;
}

void Broker::wake_waiters() {
  {
    // Under the mutex, so a waiter sees the new value or is already asleep.
    std::lock_guard<std::mutex> lock(mutex_);
    wake_word_.fetch_add(1, std::memory_order_release);
  }
  detail::futex_wake_shared(wake_word_);
}

void Broker::spin_once() {
  std::shared_ptr<const SourceList> sources;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    sources = sources_;
  }
  for (const auto& source : *sources) {
    source->dispatch();
  }
  sources.reset(); // callbacks may destroy a source

  std::deque<Task> local;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    local.swap(queue_);
  }
  for (const Task& task : local) {
    // Checked per task: an earlier callback may have unsubscribed this one.
    if (task.sub->alive.load(std::memory_order_acquire)) {
      task.sub->cb(task.msg);
    }
  }
}

std::size_t Broker::pending_count() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return queue_.size();
}

std::size_t Broker::dropped_count() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return dropped_;
}

void Broker::set_max_pending(std::size_t max_pending) {
  std::lock_guard<std::mutex> lock(mutex_);
  max_pending_ = max_pending;
}

void Broker::register_topic_type(const std::string& topic, std::uint64_t hash) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto [it, inserted] = type_bindings_.try_emplace(topic, TypeBinding{hash, 0});
  if (!inserted && it->second.hash != hash) {
    throw TypeMismatchError("topic '" + topic +
                            "' is already bound to a different payload type");
  }
  ++it->second.refs;
}

void Broker::release_topic_type(const std::string& topic, std::uint64_t hash) noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto it = type_bindings_.find(topic);
  if (it == type_bindings_.end() || it->second.hash != hash) {
    return;
  }
  if (--it->second.refs == 0) {
    type_bindings_.erase(it);
  }
}

std::optional<std::uint64_t> Broker::topic_type(const std::string& topic) const {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto it = type_bindings_.find(topic);
  if (it == type_bindings_.end()) {
    return std::nullopt;
  }
  return it->second.hash;
}

} // namespace ihrs::core
