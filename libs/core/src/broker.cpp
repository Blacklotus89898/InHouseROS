#include "ihrs/core/broker.hpp"

#include "ihrs/core/context.hpp"

namespace ihrs::core {

Broker& Broker::instance() {
    return Context::global().broker();
}

Broker::Token Broker::subscribe(const std::string& topic, Callback cb) {
  std::lock_guard<std::mutex> lock(mutex_);
  const Token token = next_token_++;
  subscribers_[topic].push_back(std::make_shared<Subscription>(token, std::move(cb)));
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
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = subscribers_.find(topic);
    if (it == subscribers_.end()) {
      return;
    }
    for (const auto& sub : it->second) {
      queue_.push_back(Task{sub, msg}); // shared entry: no callback copy
      if (queue_.size() > max_pending_) {
        queue_.pop_front(); // drop oldest: never block the publisher
        ++dropped_;
      }
    }
  }
  work_cv_.notify_all();
}

void Broker::waitForWork(std::chrono::steady_clock::time_point deadline,
                         const std::atomic<bool>& running) {
  std::unique_lock<std::mutex> lock(mutex_);
  work_cv_.wait_until(lock, deadline, [&] {
    return !queue_.empty() || !running.load(std::memory_order_relaxed);
  });
}

void Broker::wakeWaiters() {
  // Taking the mutex orders this after a waiter's last look at its flag.
  { std::lock_guard<std::mutex> lock(mutex_); }
  work_cv_.notify_all();
}

void Broker::spinOnce() {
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

std::size_t Broker::pendingCount() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return queue_.size();
}

std::size_t Broker::droppedCount() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return dropped_;
}

void Broker::setMaxPending(std::size_t max_pending) {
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
