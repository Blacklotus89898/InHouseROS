# Heartbeats Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans. Steps use
> checkbox (`- [ ]`) syntax for tracking.

**Goal:** A publisher that is alive but stuck is noticed: by readers, by ring sources and by
`ihrs topic list`.

**Architecture:** The ring header gets a `beat` word (steady-clock nanoseconds, CLOCK_MONOTONIC,
the same in every process), in spare bytes of its first cache line. `ShmRingTopicSink`
registers an event source that stamps it every 100 ms while the node's executor runs. 0 means
the publisher never beats (tools, programs without an executor, older builds): not stalled.
Publishing does not stamp, so `publish()` stays as fast.

**Spec:** option A, approved in conversation on 2026-12-25 (roadmap "Toward industry use"
item 2, second half).

## Global Constraints

- No new dependencies; sanitizers green; `minimal` builds. 100 columns.

## Review Focus

- A ring without beats (`ihrs topic pub`, bag replay, old builds) is never shown as stalled.
- A sink whose program has no executor must not break (it simply does not beat).
- The beat source must be removed before the sink's ring goes away (no use after free).

---

### Task 1: The beat in the ring (ipc)

- `RingHeader::beat` (`std::atomic<std::uint64_t>`, after `typed`).
- `ShmRingPublisher<T>::beat(std::chrono::steady_clock::time_point at = now()) noexcept`.
- `RingSubscriberBase::beat_age() const` → `std::optional<std::chrono::nanoseconds>`
  (nullopt when beat is 0; never negative).
- `RingInfo::beat_age` (same type), filled by `info()` / `inspect_ring()`.
- Tests (`tests/ipc/test_shm_ring.cpp`): no beat → nullopt; `beat()` → age under 1 s;
  `beat(now - 5s)` → age at least 5 s.

### Task 2: Sinks beat, sources tell (bridge)

- `ShmRingTopicSink` registers an `EventSource` (no futex word, `check_at` every
  `kBeatPeriod` = 100 ms) whose `dispatch()` calls `beat()`; removed in the destructor.
- `ShmRingTopicSource<T>::beat_age()` and `stalled(std::chrono::nanoseconds limit)`: connected,
  beats, and the last beat older than `limit`.
- Tests (`tests/bridge/test_bridge.cpp`): with a spinning executor the sink's ring has a fresh
  beat; after that executor stops, `stalled(300ms)` turns true within 1 s while the publisher
  is still alive; a sink with no executor gives `beat_age() == nullopt`.

### Task 3: `ihrs topic list`, docs

- PUBLISHER column: `alive`, `stalled 3.2s` (beat older than 1 s), or `dead`.
- Tool test: a ring stamped 5 s ago lists as `stalled`.
- ADR 0027, architecture.md (ring header, bridge), bridge README, apps/README (`topic list`),
  roadmap: item 2 ticked, Known gaps updated.
- Gates: debug, sanitize, tsan, minimal.
