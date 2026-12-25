# ihrs::ipc

Cross-process pub/sub over POSIX shared memory — the ultra-low-latency path
for high-rate data (IMU, encoders) between processes on the same machine.

One publisher writes samples into a ring; any number of subscribers read them. `T` is any
trivially copyable type. For text, use a struct with a `char` array.

```cpp
#include <ihrs/ipc/shm_ring.hpp>
using namespace ihrs::ipc;

// publisher process
ShmRingPublisher<Imu> pub("/imu", 256); // samples kept; a power of two
pub.publish(sample);                    // never waits

// subscriber processes, any number
ShmRingSubscriber<Imu> sub("/imu");
Imu sample;
switch (sub.receive(sample, std::chrono::milliseconds(10))) {
case Recv::Got:          break; // next sample in order
case Recv::Overwritten:  break; // newest sample; sub.dropped() counts the lost ones
case Recv::Empty:        break; // nothing new in time
case Recv::Disconnected: break; // nothing new, and the publisher is gone
}
```

Pass the topic name as a third argument to have it shown by
[`ihrs topic list`](../../apps/README.md#ihrs-topic). To find and read rings from your
own tool, see `ihrs/ipc/ring_info.hpp`.

How it works: [design](../../docs/design/shm-ring-buffer.md). How fast it is:
[benchmarks](../../docs/benchmarks.md).

If only the newest sample matters, call `try_receive()` until it returns `Empty` and keep
the last one.

A subscriber gets the samples published after it attached. For a topic that is published
once, such as a map, let it start with the newest one already there:

```cpp
ShmRingSubscriber<Map> sub("/map", std::chrono::seconds(2), Start::Latest);
```

## Ownership and lifecycle

- The publisher creates the segment and removes it on destruction. There is one publisher
  per segment: a second one throws, unless the first is dead.
- If a program is killed, its segment stays in `/dev/shm` until the publisher starts again.
  Handle `SIGINT` yourself if you want it removed on Ctrl+C.
- A subscriber throws `NoPublisherError` if the segment does not exist or is not ready
  within a timeout (2 s by default), and another `std::runtime_error` if it holds elements
  of another size or another type tag: the type's name, plus `@<version>` when it declares
  `static constexpr std::uint32_t kTypeVersion`
  ([ADR 0026](../../docs/adr/0026-check-type-tags.md)).
  Rings written by tools (`ihrs topic pub`, bag replay) carry no tag and are checked by size.
- `ShmRingPublisher::beat()` stamps a heartbeat; `beat_age()` on a subscriber says how old it
  is, so a stuck publisher can be told from a quiet one
  ([ADR 0027](../../docs/adr/0027-heartbeats-in-ring-headers.md)).
- Segments are private to your user (`0600`). Segments that others own or can open are
  refused.
- Endpoints cannot be copied and are not thread-safe; use one per thread.

## Limits

- The name, version and size of `T` are checked, not its fields: a changed layout needs a
  new `kTypeVersion`.

## Tests

`tests/ipc/` — round trips, attaching to damaged segments, killed publishers, and a
stress test that looks for torn samples. Run with `ctest --preset debug`.
