# 0015. Keep the ring as the only shared-memory transport

- Status: Accepted
- Date: 2026-12-16

## Context

Besides the ring ([ADR 0010](0010-shm-ring-buffer.md)) there was an older transport:
`GenericSHMPublisher<T>` and `GenericSHMSubscriber<T>` shared one value, guarded by a
mutex, that both sides polled at a fixed rate. `ShmTopicSink<T>` and `ShmTopicSource<T>`
connected it to topics.

Readers got duplicates, missed samples without knowing, and could not tell that a publisher
was gone. It was also slow: at 64 bytes the median latency was 1,049 µs at 1 kHz and 77 µs
at 10 kHz, against 41 µs and 2.05 µs for the ring
(same benchmark run as [`benchmarks.md`](../benchmarks.md)).

## Decision

Remove these four classes, the mutex code under them, and the `--shm-out`, `--shm-in` and
`--rate` options of `bridge`. The ring covers their use: a reader that only wants the
newest sample calls `try_receive()` until it returns `Empty`.

## Alternatives considered

- **Keep both:** the old one does two things the ring does not (see below), but nothing
  in this repository uses them.
- **Same class names on top of the ring:** the old interface is the problem, because its
  `run()` polls at a fixed rate.
- **Rename `--shm-ring-out` to `--shm-out`:** an old command line would keep working but
  mean something else. Now it fails with "unknown argument".

## Consequences

- One transport to learn, test and document. No lock is shared between processes any more,
  so a crash cannot leave one locked. This replaces
  [ADR 0008](0008-robust-shared-mutexes.md).
- **A subscriber that starts late no longer gets the last value.** It waits for the next
  sample. That hurts topics that are published once, such as a map; the publisher has to
  repeat them. (Solved later by [ADR 0018](0018-readers-choose-where-to-start.md).)
- **Only one publisher per segment.** A second one gets an error. Several publishers can
  still share a topic inside one process, with one `ShmRingTopicSink`.
