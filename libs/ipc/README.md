# ihrs::ipc

Cross-process pub/sub over POSIX shared memory — the ultra-low-latency path
for high-rate data (IMU, encoders) between processes on the same machine.

```mermaid
flowchart LR
    subgraph PUBPROC["Publisher process"]
        P["SharedMemoryPublisher\nor GenericSHMPublisher&lt;T&gt;"]
    end
    subgraph SHM["/dev/shm/&lt;name&gt;"]
        M["process-shared\npthread_mutex"]
        D["latest payload"]
    end
    subgraph SUBPROC["Subscriber process"]
        S["SharedMemorySubscriber\nor GenericSHMSubscriber&lt;T&gt;"]
    end
    P --> M --> D --> S
```

## Three APIs

| API | Payload | Use when |
| :--- | :--- | :--- |
| `SharedMemoryPublisher` / `SharedMemorySubscriber` | `std::string` (first 1 KB of the segment) | Quick bridging, text/status data |
| `GenericSHMPublisher<T>` / `GenericSHMSubscriber<T>` | any trivially copyable `T` | Only the latest value matters and polling is fine |
| `ShmRingPublisher<T>` / `ShmRingSubscriber<T>` | any trivially copyable `T` | Every sample matters, or latency does |

## Ring buffer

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
[benchmarks](../../docs/benchmarks.md). The sections below describe the two
older APIs.

## Ownership & lifecycle

- The **first publisher** for a name creates the segment and its
  `PTHREAD_PROCESS_SHARED` mutex, and `shm_unlink`s it on destruction.
- Subscribers and later publishers attach; they only `munmap`.
- Attaching waits (default 2 s, configurable on the generic endpoints) until
  the creator has sized the segment and set its `initialized` flag, then
  throws `std::runtime_error` — no SIGBUS on a half-created segment, no
  endless spin on a dead creator.
- Generic endpoints reject a `shm_size` smaller than the segment layout
  (`std::invalid_argument`); pass `sizeof(ihrs::ipc::detail::GenericLayout<T>)`
  or more. Only the creator's size matters: attachers need the layout to fit
  and map whatever size the creator chose. The legacy string endpoints round
  the size up to their fixed layout.
- Segments are owner-only (`0600`); attaching to a segment owned by another
  user is refused.
- Endpoints own their segment name (`std::string`) and are not copyable.
- `run()` blocks until `stop()`, which is async-signal-safe: call it from your
  own `SIGINT` handler. (The legacy string endpoints still install
  process-wide `SIGINT`/`SIGTERM` handlers; they are scheduled for removal.)
- Constructors throw instead of calling `exit()` (library code must not
  terminate the host process).
- The shared mutex is robust: if a process dies holding it, the next locker
  recovers it (`EOWNERDEAD`) and subscribers skip the possibly torn sample.

## Example (typed)

```cpp
#include <ihrs/ipc/generic_shm_publisher.hpp>
#include <ihrs/ipc/generic_shm_subscriber.hpp>

struct ImuSample { double ax, ay, az; };

int main() {
    ihrs::ipc::GenericSHMPublisher<ImuSample> pub(
        "/imu", sizeof(ImuSample) + 128, [](int i) {
            return ImuSample{i * 0.1, 0.0, 9.81};
        }, 200);

    ihrs::ipc::GenericSHMSubscriber<ImuSample> sub(
        "/imu", sizeof(ImuSample) + 128, [](const ImuSample& s) {
            // consume at 200 Hz
        }, 200);

    std::thread t([&] { sub.run(); });
    pub.run();   // blocks until pub.stop() (e.g. from your SIGINT handler)
    sub.stop();
    t.join();
}
```

## Known limitations of the older APIs

- Latest-value semantics only: no queueing, no per-subscriber cursors.
- Polling at a fixed rate: duplicates and skipped samples are possible
  (the [ring buffer](../../docs/design/shm-ring-buffer.md) fixes both).
- No type or version check across processes: both sides must agree on `T`.

## Tests

`tests/ipc/` — round trips on live segments, prompt stop, crash recovery, and a
ring stress test that looks for torn samples. Run with `ctest --preset debug`.
