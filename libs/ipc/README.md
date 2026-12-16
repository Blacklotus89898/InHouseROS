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

## Two APIs

| API | Payload | Use when |
| :--- | :--- | :--- |
| `SharedMemoryPublisher` / `SharedMemorySubscriber` | `std::string` (first 1 KB of the segment) | Quick bridging, text/status data |
| `GenericSHMPublisher<T>` / `GenericSHMSubscriber<T>` | any trivially copyable `T` | Structured high-rate data (best perf) |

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

## Known limitations

- Latest-value semantics only: no queueing, no per-subscriber cursors.
- Polling at a fixed rate: duplicates and skipped samples are possible
  (the proposed [ring buffer](../../docs/design/shm-ring-buffer.md) fixes both).
- No type or version check across processes: both sides must agree on `T`.

## Tests

`tests/ipc/` — real publisher/subscriber roundtrip on a live segment plus
prompt-stop behavior. Run with `ctest --preset debug`.
