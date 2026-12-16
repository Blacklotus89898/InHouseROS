# 0005. Queue on publish, dispatch on one thread, drop the oldest when full

- Status: Accepted
- Date: 2026-09-14 (recorded 2026-12-16)

## Context

Subscriber callbacks need a thread to run on, and a slow subscriber must not
stall a sensor publisher or grow memory without limit.

## Decision

`Broker::publish()` only queues one task per subscriber. `Broker::spinOnce()`,
normally called by the `Executor`, runs the callbacks on its own thread. The
queue is bounded (1024 tasks by default); when it is full the oldest task is
dropped and `droppedCount()` increases.

## Alternatives considered

- **Call subscribers directly from `publish()`.** Lowest latency, but callbacks
  then run on any publisher's thread and need their own locking.
- **Thread pool.** More throughput, but every callback must be thread-safe.
- **Block the publisher, or drop the newest.** Blocking breaks control-loop
  timing; dropping the newest keeps stale robot state.

## Consequences

- With one spinning thread, callbacks never race each other.
- Delivery latency is bounded by the executor period, not by the publish call.
- The bound is shared by all topics, so one busy topic can evict another's
  messages. `QoS::depth` is accepted but not enforced yet.
