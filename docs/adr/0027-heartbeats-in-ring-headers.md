# 0027. Put the publisher's heartbeat in its ring's header

- Status: Accepted
- Date: 2026-12-25

## Context

A dead publisher is noticed: it holds a `flock()` on its segment, which the kernel drops when
the process ends ([ADR 0003](0003-shm-segment-attach-protocol.md)). A publisher that is alive
but stuck, such as a program whose executor is blocked, looked the same as one with nothing
to say.

## Decision

The ring header gets a `beat` word: `CLOCK_MONOTONIC` nanoseconds (the same clock in every
process on the machine) of the publisher's last heartbeat, 0 if it never beats. It sits in
spare bytes of the header's first cache line, like `typed` ([ADR 0026](0026-check-type-tags.md)),
so the layout and the ring version stay.

- `ShmRingPublisher<T>::beat()` stamps it. Publishing does not, so `publish()` costs the same.
- `ShmRingTopicSink` registers an event source due every 100 ms, so the beat comes from the
  node's executor: a beat says the executor runs.
- Readers get its age (`beat_age()`, `RingInfo::beat_age`); `ShmRingTopicSource::stalled(limit)`
  says the publisher is there but has not beaten for longer than `limit`.
- `ihrs topic list` and `top` show `stalled 3.2s` once the last beat is over a second old.
- A ring that never beats (tools, programs without an executor, older builds) is never called
  stalled.

## Alternatives considered

- A registry segment per program, with `ihrs node list`: covers programs that publish
  nothing, but adds a new kind of segment, its cleanup and a command, while readers care
  about the topics they read.
- Stamping in `publish()`: a clock read on the hot path, and a quiet topic would look stuck.

## Consequences

- Each ring sink wakes its executor every 100 ms.
- Only programs that publish through shared memory are covered.
- A program that publishes from its own thread while its executor is stuck is shown as
  stalled although samples still arrive: the beat is about the executor.
- Nothing acts on a stall yet: a supervisor (roadmap item 4) could restart such a program.
