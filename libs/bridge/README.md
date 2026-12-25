# ihrs::bridge

Connects typed topics to shared memory and UDP, so an application does not have to
wire callbacks to transports by hand. Header-only.

| Class | Direction |
| :--- | :--- |
| `ShmRingTopicSink<T>` | topic → shared-memory ring, every sample, written inside `publish()`; `QoS::depth` sets its size; beats every 100 ms while its executor runs |
| `ShmRingTopicSource<T>` | shared-memory ring → topic, read by the executor; waits for its publisher, also after a restart; `stalled(limit)` tells a stuck publisher |
| `UdpTopicSink<T>` | topic → UDP, one datagram per message |
| `UdpTopicSource<T>` | UDP → topic; datagrams that are not a `T` are dropped and counted |

`T` must be trivially copyable, and both ends must be built with the same struct:
nothing on the wire identifies the type yet. Sinks create their segment; sources
wait until it exists, so programs can start in any order
([ADR 0017](../../docs/adr/0017-sources-wait-for-their-publisher.md)).

A source delivers samples published after it connected. Pass `ihrs::ipc::Start::Latest` to
get the newest earlier one first, for example for a map that is published once.

```cpp
#include <ihrs/bridge/udp_bridge.hpp>
#include <ihrs/core/context.hpp>

auto node = ihrs::core::Context::global().create_node("robot");
ihrs::bridge::UdpTopicSink<Imu> sink(node, "/imu", "192.168.1.20", 9870);
// everything published on /imu is now sent over UDP while the executor spins
```

The [`bridge`](../../apps/README.md) tool does the same from the command line, for
the types compiled into it:

```bash
bridge --shm-ring-out /imu:/imu_ring:Imu --udp-in /cmd:9871:Text64
```

Tests: `tests/bridge/`. Wire format: a 16-byte header with the hash of the type's tag, then
the payload ([ADR 0002](../../docs/adr/0002-one-udp-datagram-per-message.md),
[ADR 0026](../../docs/adr/0026-check-type-tags.md)).
