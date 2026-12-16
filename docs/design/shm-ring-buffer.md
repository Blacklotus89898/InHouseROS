# Design: shared-memory ring buffer

Status: implemented in `ihrs/ipc/shm_ring.hpp`. Decision record:
[ADR 0010](../adr/0010-shm-ring-buffer.md). Measurements:
[benchmarks](../benchmarks.md).

## Goal

Cross-process topics that behave like a short queue instead of a polled variable:

- the publisher never waits for a reader;
- a reader wakes when data arrives, instead of polling;
- a reader never receives a half-written sample;
- a reader knows how many samples it missed;
- a reader can tell that the publisher died.

Non-goals: several publishers on one ring, samples for late joiners, a stable
cross-compiler format, and platforms other than Linux.

## Layout

```
RingHeader
  atomic<uint64_t> magic                   written last: the ring is ready
  version, element_size, capacity          checked on attach; mismatch throws
  atomic<uint64_t> published               samples published so far
  atomic<uint32_t> wake                    low 32 bits of published; futex word
  char topic[128], type[128]               for people and tools, never compared

RingSlot[capacity], each aligned to a cache line
  atomic<uint64_t> seq
  atomic<uint64_t> words[(sizeof(T) + 7) / 8]
```

The payload is stored as atomic words because a reader may copy a slot while the
writer changes it. With a plain `T` that is a data race, which is undefined
behaviour even if the copy is thrown away afterwards.

The futex word is separate because futexes are 32-bit and `published` is 64-bit.

## Protocol

Samples are numbered from 1. Sample `n` goes in slot `(n - 1) % capacity`. A slot
with `seq == 2n` holds sample `n`; an odd `seq` means the writer is inside it.

Writer, for sample `n`:

1. `seq.store(2n - 1, relaxed)`
2. store each payload word, **release**
3. `seq.store(2n, release)`
4. `published.store(n, release)`, `wake.store(n, release)`, `futex(FUTEX_WAKE)`

Reader, expecting sample `n`:

1. `w = wake.load(acquire)`
2. if `published.load(acquire) < n`, sleep with `futex(FUTEX_WAIT, w)` and go to 1
3. if `seq.load(acquire) != 2n`, the sample is lost: go to 6
4. load each payload word, **acquire**
5. if `seq.load(relaxed)` is still `2n`, the sample is good
6. otherwise set `n` to the newest sample, count the skipped ones, retry from 3

**Why a torn sample cannot pass.** Suppose step 4 reads a word written for a later
sample. That word was stored with release after the odd `seq` of the later sample,
and loaded with acquire, so the reader's second look at `seq` in step 5 must see
that odd value or something newer. It is not `2n`, and the copy is rejected.

**Why no wake-up is lost.** The reader loads `wake` before it checks for data. If the
writer publishes in between, `wake` no longer equals `w` and the wait returns at once.

**Many readers.** Readers never write to the ring. Each keeps its own position in
private memory and maps the segment read-only, so readers need no registration or
clean-up and cannot disturb each other.

## Publisher liveness

The publisher holds an exclusive `flock()` on the segment for its lifetime. The
kernel releases it when the process dies, however it dies. On timeout, a subscriber
tries to take a shared lock: if that works, the publisher is gone.

The same lock lets a restarted publisher replace the segment of a dead one, and stops
a second publisher from taking over a live one.

Rejected:

- **Heartbeat field.** Cannot tell an idle publisher from a dead one without an
  extra thread.
- **Robust mutex held for life.** Reports the death of a *thread*, so it misfires when
  the constructing thread ends before the publisher does.
- **Publisher pid.** Needs a guard against pid reuse and fails across containers.

Limit: a child created by `fork()` shares the lock, so a publisher that forks looks
alive until the child exits or calls `exec()`.

## Limits

- Only x86-64 has been tested. The argument above relies on the C++ memory model, not
  on x86, but weaker hardware such as ARM could expose a mistake that x86 hides.
- The subscriber copies each sample out. Large payloads would gain from reading in
  place, as iceoryx2 does.
- The header checks the element size, not the type: two structs of the same size are
  not told apart.
- After `Disconnected`, a new subscriber is needed. `ShmRingTopicSource` does this
  by itself.
