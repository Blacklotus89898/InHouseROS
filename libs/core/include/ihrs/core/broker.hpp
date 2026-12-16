#pragma once

#include <cstddef>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "ihrs/core/event_source.hpp"
#include "ihrs/core/message.hpp"

namespace ihrs::core {

/// Thrown when an endpoint binds a payload type to a topic that is already
/// bound to a different payload type (typed API, see type_support.hpp).
class TypeMismatchError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

/// Thread-safe in-process publish/subscribe broker.
///
/// Subscriptions are asynchronous: publish() enqueues a task per matching
/// subscriber, and spin_once() executes all pending tasks on the calling
/// thread. This mirrors the single-threaded executor model used by ROS:
/// callbacks never run concurrently with each other inside one process.
///
/// Two things work differently. A direct subscriber runs inside publish(), on
/// the publishing thread. An EventSource brings in work from outside the
/// process; spin_once() serves it before the queue.
///
/// Queue bounds: each broker bounds the number of pending tasks
/// (default kDefaultMaxPending). When the bound is reached, the oldest
/// pending task is dropped so publishers are never blocked by a slow
/// consumer. Inspect dropped_count() to monitor back-pressure.
///
/// Lifetime: unsubscribe() also cancels tasks already queued for that
/// subscription, so a callback never runs after its unsubscribe() returns
/// on the spinning thread (or from inside a callback). Unsubscribing from
/// another thread while spin_once() runs may still let one in-flight call
/// finish; stop the executor first when destroying callback owners.
class Broker {
public:
  using Callback = std::function<void(MessagePtr)>;
  using Token = std::uint64_t;

  /// Tokens returned by subscribe(); 0 is never a valid token.
  static constexpr Token kInvalidToken = 0;
  /// Default bound on pending (not yet dispatched) tasks.
  static constexpr std::size_t kDefaultMaxPending = 1024;

  /// Process-wide default broker (dependency injection point for tests).
  static Broker& instance();

  Broker(const Broker&) = delete;
  Broker& operator=(const Broker&) = delete;

  /// Registers a callback for a topic and returns its token.
  /// The same callback may be registered multiple times (distinct tokens).
  [[nodiscard]] Token subscribe(const std::string& topic, Callback cb);

  /// Registers a callback that runs inside publish(), on the publisher's
  /// thread, without passing through the queue. It must be quick and
  /// thread-safe. After unsubscribe() from another thread, one call that
  /// already started may still finish.
  [[nodiscard]] Token subscribe_direct(const std::string& topic, Callback cb);

  /// Removes a previously subscribed callback. Unknown tokens are ignored.
  void unsubscribe(const std::string& topic, Token token);

  /// Enqueues msg for delivery to every subscriber of the topic.
  /// Null messages are ignored. Non-copyable through the queue boundary.
  void publish(const std::string& topic, MessagePtr msg);

  /// Serves an outside source from spin_once(), and lets an executor sleep on
  /// it. Where the kernel cannot wait for several events, a helper thread per
  /// source wakes the executor instead.
  void add_source(std::shared_ptr<EventSource> source);

  /// Removes a source. A dispatch() running on another thread may still finish.
  void remove_source(const std::shared_ptr<EventSource>& source);

  /// Serves the sources, then dispatches all pending tasks on the calling
  /// thread, oldest first.
  void spin_once();

  /// Number of tasks enqueued but not yet dispatched.
  [[nodiscard]] std::size_t pending_count() const;

  /// Total tasks dropped because the pending bound was exceeded.
  [[nodiscard]] std::size_t dropped_count() const;

  /// Changes the pending-task bound. Must not be called concurrently
  /// with publish()/spin_once().
  void set_max_pending(std::size_t max_pending);

  /// --- Typed-topic registry (see type_support.hpp) --------------------

  /// Binds a payload type hash to a topic (ref-counted). Throws
  /// TypeMismatchError if the topic is bound to a different hash.
  void register_topic_type(const std::string& topic, std::uint64_t hash);

  /// Releases one reference taken by register_topic_type(); the binding
  /// is removed at zero references. Unknown pairs are ignored.
  void release_topic_type(const std::string& topic, std::uint64_t hash) noexcept;

  /// The bound hash for a topic, or nullopt if unbound.
  [[nodiscard]] std::optional<std::uint64_t> topic_type(const std::string& topic) const;

  ~Broker();

private:
  Broker();
  friend class Context;  // only Context may construct a broker
  friend class Executor; // sleeps on the queue

  Token add_subscription(const std::string& topic, Callback cb, bool direct);

  /// Changes whenever there may be something new to do.
  [[nodiscard]] std::uint32_t wake_count() const noexcept {
    return wake_word_.load(std::memory_order_acquire);
  }

  /// Blocks until a task is pending, a source needs service, wake_count() is
  /// no longer `seen` or `deadline` passes. May return early. Read `seen`
  /// before checking whatever else could make waiting wrong.
  void wait_for_work(std::chrono::steady_clock::time_point deadline, std::uint32_t seen);

  /// Ends every wait_for_work(). Lock-free: may run in a signal handler.
  void wake_waiters() noexcept;

  /// Shared between the subscriber list and queued tasks; `alive` is
  /// cleared on unsubscribe so stale queued tasks are skipped.
  struct Subscription {
    Subscription(Token token, Callback callback, bool run_in_publish)
        : id(token), cb(std::move(callback)), direct(run_in_publish) {}
    Token id;
    Callback cb;
    bool direct;
    std::atomic<bool> alive{true};
  };
  using SubscriptionPtr = std::shared_ptr<Subscription>;

  struct Task {
    SubscriptionPtr sub;
    MessagePtr msg;
  };

  struct TypeBinding {
    std::uint64_t hash;
    std::size_t refs;
  };

  using SourceList = std::vector<std::shared_ptr<EventSource>>;
  class Relay; // helper thread for kernels without futex_waitv()

  mutable std::mutex mutex_;
  std::atomic<std::uint32_t> wake_word_{0}; // changes to end a wait
  int sleepers_ = 0;                        // threads in wait_for_work()
  std::shared_ptr<const SourceList> sources_; // replaced, never modified
  std::unordered_map<std::string, std::vector<SubscriptionPtr>> subscribers_;
  std::deque<Task> queue_;
  std::unordered_map<std::string, TypeBinding> type_bindings_;
  Token next_token_ = 1;
  std::size_t max_pending_ = kDefaultMaxPending;
  std::size_t dropped_ = 0;
  std::unordered_map<EventSource*, std::unique_ptr<Relay>> relays_; // last: they use the rest
};

} // namespace ihrs::core
