# 0012. Let the executor sleep on shared memory directly

- Status: Accepted
- Date: 2026-12-16

## Context

A message between two nodes woke three threads: the sender's executor, which wrote it
to the ring, the bridge's worker, which read it, and the receiver's executor, which ran
the callback. Waking a sleeping thread takes Linux about 40 µs at 1 kHz on the test
machine, so this was almost all of the latency ([benchmarks](../benchmarks.md)).

## Decision

Only the receiver's executor is woken.

- **Sending:** a *direct subscriber* runs inside `publish()`, on the publisher's thread.
  `ShmRingTopicSink` uses one to write to the ring at once.
- **Receiving:** an `EventSource` gives the executor a futex word to sleep on, next to
  the broker's own. `ShmRingTopicSource` is one, so the executor wakes when another
  process publishes, and reads the ring itself.

Waiting on several words needs `futex_waitv()`, added in Linux 5.16. On older kernels the
broker starts a small helper thread per source that only wakes the executor. This costs
one more wake-up and changes nothing else. `IHRS_NO_FUTEX_WAITV=1` forces it, and the
tests run both ways.

## Alternatives considered

- **`epoll` with an `eventfd` per reader.** Works on any kernel, but publishers would have
  to know every reader; ring readers do not register.
- **Run callbacks on the bridge's worker.** Also removes a wake-up, but callbacks would
  then run on several threads, against
  [ADR 0005](0005-queue-on-publish-dispatch-on-one-thread.md).
- **Polling instead of sleeping.** Faster still, but keeps a CPU core busy. It can be
  added later as an option.

## Consequences

- One wake-up per message instead of three, and no thread per ring source.
- Messages reach the ring even if the sender runs no executor.
- `publish()` now does the copy into the ring itself, and publishing threads briefly
  wait for each other when they share a sink.
- Direct callbacks run on any publishing thread, so they must be thread-safe. The default
  subscriber is unchanged.
- An executor with ring sources wakes every 50 ms to check that the publishers are alive.
