# 0010. Add a lock-free ring buffer for shared memory

- Status: Accepted
- Date: 2026-12-16

## Context

The existing segment holds one value that both sides poll at a fixed rate. Readers
see duplicates, miss samples without knowing, and wait about one period for new data.

## Decision

Add `ShmRingPublisher<T>` and `ShmRingSubscriber<T>`: one segment with a ring of
slots, one writer and any number of readers.

- Each slot has a sequence number that is odd while the writer is inside it, so a
  reader can reject a half-written or overwritten sample.
- The writer overwrites the oldest sample and never waits. A reader that falls behind
  jumps to the newest sample and counts what it lost.
- Readers sleep on a futex instead of polling.
- A `flock()` held by the publisher tells readers whether it is alive.

The protocol and its correctness argument are in
[`design/shm-ring-buffer.md`](../design/shm-ring-buffer.md), the measurements in
[`benchmarks.md`](../benchmarks.md).

## Alternatives considered

- **Keep the mutex, add a queue and a shared condition variable.** Easier to verify,
  but a slow or stopped reader can delay the publisher.
- **One ring per subscriber.** The first plan. It is not needed: readers never write,
  so one ring serves all of them at no extra publish cost.
- **Memory fences instead of release/acquire on every payload word.** The textbook
  form, but ThreadSanitizer does not support `atomic_thread_fence`. On x86 both
  compile to plain loads and stores.
- **Use iceoryx2.** Proven, but writing the IPC layer is the point of this project.
  It serves as the benchmark reference instead.

## Consequences

- The publisher never waits, and readers know exactly how many samples they missed.
- Samples are copied in and out, so large payloads cost more than with a zero-copy
  design.
- The latest-value classes remain for now; the API cleanup decides their future.
