# 0001. Cancel queued broker tasks on unsubscribe

- Status: Accepted
- Date: 2026-12-14

## Context

`Broker::publish()` enqueued one closure per subscriber holding a *copy* of the
callback; `spinOnce()` ran them later. `Subscriber` is RAII and unsubscribes in
its destructor, but that only removed it from the subscriber map: tasks already
queued still called the copied callback. Callbacks usually capture `this` (every
bridge does), so destroying a subscriber with a message pending was a
heap-use-after-free. An ASan probe confirmed it; the original review (C1) had
marked the issue fixed.

Regression tests: `BrokerTest.PendingMessageNotDeliveredAfterSubscriberDestroyed`,
`BrokerTest.UnsubscribeDuringDispatchSkipsQueuedSibling`.

## Decision

Each subscription is a heap record `{id, callback, atomic<bool> alive}` shared
(`shared_ptr`) between the subscriber list and every queued task. `unsubscribe()`
clears `alive`; `spinOnce()` checks it immediately before each call. The queue is
a `std::deque<{subscription, message}>`.

Guarantee: after `unsubscribe()` returns on the spinning thread, or from inside a
callback, that callback never runs again. Unsubscribing from *another* thread
while `spinOnce()` is mid-call can still let that one call finish; destroying
callback owners still requires stopping the executor first (documented).

## Alternatives considered

- **Purge matching tasks from the queue in `unsubscribe()`.** O(queue) under the
  lock, and misses tasks already swapped into `spinOnce()`'s local batch.
- **Look callbacks up by token at dispatch time.** Correct, but a map lookup per
  message, and the record would still need protecting during the call.
- **Block `unsubscribe()` until an in-flight call finishes** (as rclcpp does).
  The full fix for cross-thread teardown, but it deadlocks if a callback
  destroys its own subscriber. Deferred until a multi-threaded executor exists.

## Consequences

- Fixes the use-after-free for the single-threaded model the project documents.
- Faster publish: a `shared_ptr` copy instead of copying a `std::function` per
  subscriber under the lock; drop-oldest is O(1) instead of `vector::erase(begin)`.
- Cost: one atomic load per dispatch; queued tasks keep a subscription record
  alive until dispatched or dropped.
