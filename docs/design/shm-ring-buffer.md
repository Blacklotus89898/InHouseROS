# Design: SHM v2 ring buffer

Status: proposed, not implemented. Decision record:
[ADR 0010](../adr/0010-shm-ring-buffer.md). Order of work: [roadmap](../roadmap.md).

## Goal

Cross-process topics that behave like a short queue instead of a polled variable:

- the publisher never waits for a reader;
- a reader wakes when data arrives, instead of polling;
- a reader never receives a half-written sample;
- a reader knows how many samples it missed;
- a reader can tell that the publisher died.

```cpp
ShmRingPublisher<Imu> pub("/imu_ring", /*capacity=*/256); // power of two
pub.publish(sample);

ShmRingSubscriber<Imu> sub("/imu_ring");
switch (sub.receive(sample, 10ms)) {
    case Recv::Got:          break; // next sample in order
    case Recv::Overwritten:  break; // newest sample; older ones were lost
    case Recv::Empty:        break; // timeout, nothing new
    case Recv::Disconnected: break; // timeout, and the publisher is gone
}
```

Non-goals: several readers on one ring, a stable on-disk or cross-compiler
format, and platforms other than Linux.

## Segment layout

```
Header (cache-line aligned)
  magic, version, element_size, capacity   checked on attach; mismatch throws
  publisher_pid, publisher_start_time      identifies the publisher process
  atomic<bool>     initialized
  atomic<uint64_t> published               samples published so far
  atomic<uint32_t> wake                    futex word

slots[capacity] (each padded to a cache line)
  atomic<uint64_t> seq
  atomic<uint64_t> timestamp_ns
  atomic<uint64_t> words[(sizeof(T) + 7) / 8]
```

The payload is stored as atomic words because the reader may copy a slot while
the writer changes it. With a plain `T` that is a data race, which is undefined
behaviour even if the copy is thrown away afterwards.

The futex word is separate because futexes are 32-bit and `published` is 64-bit.

## Protocol

Samples are numbered from 1. Sample `n` goes in slot `(n - 1) % capacity`. A slot
with `seq == 2n` holds sample `n`; an odd `seq` means the writer is inside it.

Writer, for sample `n`:

1. `seq.store(2n - 1, relaxed)`, then `atomic_thread_fence(release)`
2. store the timestamp and payload words, relaxed
3. `seq.store(2n, release)`
4. `published.store(n, release)`
5. `wake.fetch_add(1, release)`, then `futex(FUTEX_WAKE)`

Reader, expecting sample `n`:

1. `w = wake.load(acquire)`
2. `p = published.load(acquire)`. If `p < n`, `futex(FUTEX_WAIT, w)` with the time
   left, then go to 1. On timeout return `Empty` or `Disconnected`.
3. `s = seq.load(acquire)`. If `s != 2n`, the sample is lost: go to 6.
4. copy the words, relaxed, then `atomic_thread_fence(acquire)`
5. if `seq.load(relaxed)` is still `2n`, return `Got`
6. set `n` to the newest published sample, add the skipped count to `dropped`,
   and retry from 3. Return `Overwritten` on success.

Loading `wake` before `published` prevents a lost wake-up: if the writer publishes
in between, the futex value has changed and the wait returns at once.

Step 1 of the writer is what makes this safe. Without the odd marker, a slot keeps
its old, valid-looking `seq` while new payload bytes are written, and the reader's
second check passes on torn data. An earlier version of this plan had that bug.

## Publisher liveness

On timeout, the reader checks that `publisher_pid` is alive and still has the
recorded start time (from `/proc/<pid>/stat`), which guards against pid reuse.

- A heartbeat updated by `publish()` cannot tell an idle publisher from a dead one
  without an extra thread.
- A robust mutex held for life reports the death of a *thread*, so it misfires when
  the constructing thread ends before the publisher does.

Limitation: the check does not work across containers with separate pid
namespaces.

## Steps

Each step lands with all presets green.

| # | Step | Acceptance |
| :- | :--- | :--- |
| 1 | Ring core in plain memory, `detail/spsc_ring.hpp` | Two threads, 1M samples whose words must all match: no torn sample with a small capacity, and received + dropped = published |
| 2 | Futex wrapper, placement in an `ShmSegment` | Foreign header rejected; no lost wake-up in a ping-pong test |
| 3 | Public API and liveness | `Disconnected` after `SIGKILL` of a forked publisher; `Empty` for an idle one |
| 4 | Bridge endpoints | `QoS::depth` sets the capacity; drop counts are exposed |
| 5 | Benchmark against v1 | Better p99 latency than v1 at 1 and 10 kHz |

## Risks

- **ThreadSanitizer does not model `atomic_thread_fence`.** The payload words are
  atomic, so no false race is expected, but TSan cannot prove the fences right
  either. The word-matching test in step 1 covers that, and should also run on ARM.
- **Copying word by word may be slower than `memcpy`** for large payloads. The
  benchmark should include a size sweep.

## Compatibility

`GenericSHMPublisher<T>` and `GenericSHMSubscriber<T>` stay until the ring replaces
them in the bridge; they are then removed in the API cleanup.
