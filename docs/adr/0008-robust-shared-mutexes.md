# 0008. Guard shared memory with robust process-shared mutexes

- Status: Superseded by [0015](0015-one-shared-memory-transport.md)
- Date: 2026-09-14 (recorded 2026-12-16)

## Context

A mutex in shared memory outlives the process that locked it. If a publisher was
killed while holding a plain one, every subscriber blocked forever.

## Decision

Segment mutexes are `PTHREAD_PROCESS_SHARED` and `PTHREAD_MUTEX_ROBUST`. The next
process to lock after a crash gets `EOWNERDEAD`, marks the mutex consistent and
continues. Publishers then overwrite the payload; subscribers skip that sample,
because it may be half-written.

## Alternatives considered

- **`pthread_mutex_timedlock`.** Cannot tell a dead owner from a slow one.
- **Lock-free protocol.** Removes the problem, but is harder to get right. It is
  the direction of SHM v2 (ADR 0010).

## Consequences

- A crash costs at most one sample.
- Every lock site must handle the recovered state, so all of them go through
  `detail::lock()`.
