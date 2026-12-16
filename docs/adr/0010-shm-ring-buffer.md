# 0010. Replace the single-slot segment with a lock-free ring buffer

- Status: Proposed
- Date: 2026-12-16

## Context

The current segment holds one value that both sides poll at a fixed rate. Readers
see duplicates, miss samples without knowing, and wait up to one period for new
data.

## Decision

SHM v2 uses one segment per publisher–subscriber pair, holding a ring of slots.
Each slot has a sequence number that is odd while the writer is inside it, so a
reader can detect a half-written or overwritten sample. Readers sleep on a futex
instead of polling. The protocol is specified in
[`design/shm-ring-buffer.md`](../design/shm-ring-buffer.md).

## Alternatives considered

- **Keep the mutex, add a queue and a shared condition variable.** Easier to
  verify, but a slow reader can still delay the publisher. It is the fallback if
  benchmarks show no real gain from going lock-free.
- **One ring shared by many readers.** Saves memory, but needs per-reader cursors
  and cleanup when a reader dies.
- **Use iceoryx2.** Proven, but writing the IPC layer is the point of this
  project. It serves as a benchmark reference instead.

## Consequences

- The publisher never waits, and readers know exactly how many samples they missed.
- Memory and publish cost grow with the number of subscribers.
- Lock-free code needs stress tests under ThreadSanitizer before it is trusted.
- Accept or reject this ADR after the v1 benchmarks (see the roadmap).
