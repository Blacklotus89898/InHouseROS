# 0011. Wake the executor when a message is published

- Status: Accepted
- Date: 2026-12-16

## Context

The executor dispatched messages once per cycle, so each one waited for the next
cycle: about 0.5 ms on average at 1 kHz and 5 ms at 100 Hz. The
[benchmarks](../benchmarks.md) showed that this wait was longer than any transport,
and longer than a whole ROS 2 trip between two processes.

## Decision

`publish()` wakes the executor, which dispatches at once. Between cycles the executor
sleeps on the broker's queue instead of its own condition variable.

The rate given to `spin(hz)` now applies only to timers and `Node::onUpdate()`. Each
wake-up dispatches one batch and then checks the clock, so a stream of messages cannot
hold up a cycle or `stop()`. Everything still runs on one thread, as decided in
[ADR 0005](0005-queue-on-publish-dispatch-on-one-thread.md).

## Alternatives considered

- **A higher cycle rate.** Trades CPU time for latency, and changes the control rate.
- **A separate `spin()` without a rate.** Users would have to choose between fast
  messages and `onUpdate()`, though most robots need both.
- **Wake on timers too.** Useful, but it changes the rule that a timer fires at most
  once per cycle. Left for when something needs it.

## Consequences

- Message latency no longer depends on the cycle rate.
- The executor wakes more often when messages are spread out; it still sleeps when
  idle.
- A callback that publishes to its own topic used to run once per cycle. It now runs
  as fast as it can.
- Callbacks can now run between two `onUpdate()` calls, not only just before one.
  They still never overlap.
- An executor must not outlive its `Context`, because `stop()` uses the broker.
