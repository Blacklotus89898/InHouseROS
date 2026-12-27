# InHouseROS Architecture

This document describes the system architecture of InHouseROS **as it is
today**: how the libraries relate, how data flows, and what the threading
and memory models are.

> For the reasons behind the design, see the [decision records](adr/README.md);
> for planned work, the [roadmap](roadmap.md).

> All diagrams are [Mermaid](https://mermaid.js.org/) and render on GitHub and in
> most Markdown viewers.

---

## 1. System context

InHouseROS sits between robot hardware (sensors, actuators) and the consumer
world (nodes, tools, dashboards). Each communication scope uses the cheapest
transport that satisfies its latency budget.

```mermaid
flowchart LR
    subgraph HW["Robot hardware"]
        SENS["Sensors\n(IMU, encoders, camera)"]
        ACT["Actuators\n(drives, grippers)"]
    end

    subgraph IHRS["InHouseROS runtime"]
        IPC["ihrs::ipc\nshared memory pub/sub"]
        CORE["ihrs::core\nBroker / Node / Executor"]
        TRANSPORT["ihrs::transport\nTCP / UDP / ZMQ / MQTT / WebRTC"]
        ALGO["ihrs::algo\nplanning, control, localization,\nkinematics, perception, decision"]
    end

    subgraph CONSUMERS["Consumers"]
        NODES["Robot nodes"]
        TOOLS["Operator tools\n(bridge)"]
        FLEET["Fleet / browser clients"]
    end

    SENS -- "high-rate state" --> IPC
    IPC -- "latest sample" --> CORE
    CORE --> ALGO
    ALGO -- "commands" --> ACT
    CORE <--> TRANSPORT
    TRANSPORT --> NODES
    CORE --> TOOLS
    TRANSPORT --> FLEET
```

## 2. Library layering

Dependencies point strictly downward. Nothing in `ipc` or `transport` knows
about `core`; `ihrs::bridge` is the only library that combines them.

```mermaid
flowchart TD
    APPS["apps\n(demo nodes, bridges, tools)"]

    subgraph LIBS["Libraries"]
        BRIDGE["ihrs::bridge\ntopics to SHM and UDP"]
        CORE["ihrs::core\nin-process pub/sub middleware"]
        IPC["ihrs::ipc\nPOSIX shared memory"]
        TRANSPORT["ihrs::transport\nsockets (TCP/UDP),\noptional ZMQ/MQTT/WebRTC"]
        ALGO["ihrs::algo\nrobotics algorithms\n(Eigen, optional SDL2)"]
    end

    STDLIB["C++20 standard library\npthreads, POSIX shm"]

    APPS --> BRIDGE
    BRIDGE --> CORE
    BRIDGE --> IPC
    BRIDGE --> TRANSPORT
    APPS --> CORE
    APPS --> IPC
    APPS --> TRANSPORT
    APPS --> ALGO
    CORE --> STDLIB
    IPC --> STDLIB
    TRANSPORT --> STDLIB
    ALGO --> STDLIB
```

## 3. Core middleware design

### 3.1 Class model

```mermaid
classDiagram
    class Message {
        <<abstract>>
        +~Message()
    }

    class Broker {
        <<one per Context>>
        +subscribe(topic, cb) Token
        +unsubscribe(topic, token) void
        +publish(topic, msg) void
        +spin_once() void
        +pending_count() size_t
        +dropped_count() size_t
        -subscribers_ : map
        -queue_ : deque of tasks
        -max_pending_ : size_t
    }

    class Pub~T~ {
        +publish(const T&) void
        +topic() string
    }

    class Sub~T~ {
        callback(const T&)
        -token_ : Token
        -unsubscribe on destruction
    }

    class Executor {
        +add_node(Node*) void
        +spin(hz) void
        +add_timer(period, cb) TimerId
        +stop() void
    }

    class Node {
        <<abstract>>
        +on_init() void
        +on_update(dt) void
    }

    Message <|-- TypedMessage~T~
    Pub~T~ --> Broker : enqueue
    Sub~T~ --> Broker : register and remove
    Broker o-- Message : shared_ptr queue
    Executor --> Broker : spin_once
    Executor o-- Node : raw pointer
```

Key decisions:

| Decision | Rationale |
| :--- | :--- |
| Broker is owned by a `Context` | `Context::global()` preserves the simple default; local contexts give isolation and DI for tests |
| RAII `Sub<T>` with tokens | Destroying a subscriber can never leave a dangling callback |
| Bounded queue, drop-oldest | A slow consumer can never block a high-rate publisher; drops are observable via `dropped_count()` |
| Callbacks run in `spin_once()` | Single-threaded execution per process — no callback races, like ROS 1 spin model |
| `Node` is a plain object | Executor stores a reference; lifetime is explicit and cheap |

### 3.2 Publish/subscribe sequence

```mermaid
sequenceDiagram
    participant P as Publisher (thread A)
    participant B as Broker (mutex-protected)
    participant Q as Pending queue (bounded)
    participant E as Executor (thread B)
    participant S as Subscriber callbacks

    P->>B: publish("odom", msg)
    B->>B: lock, find subscribers of "odom"
    B->>Q: enqueue 1 task per subscriber
    Note over Q: if full: drop oldest,<br/>dropped_count()++
    B-->>P: return (non-blocking)

    B-->>E: wake up
    E->>B: spin_once()
    B->>B: lock, swap(queue_, local)
    B->>S: run callbacks (oldest first)
    E->>E: if a cycle is due: Node::on_update(dt) for each node
```

### 3.3 Executor cycle

```mermaid
flowchart LR
    D{"sleep until\nmessage, timer, cycle or stop()"}
    D -- "cycle due" --> T["run due timers"]
    T --> B["Broker::spin_once()\ndispatch messages"]
    B --> C["Node::on_update(dt)\nfor every node"]
    C --> D
    D -- "timer due" --> R["run due timers"]
    R --> M
    D -- "message" --> M["Broker::spin_once()\ndispatch messages"]
    M --> D
    D -- "stop()" --> E["return"]
```

Messages are dispatched as they arrive; the rate given to `spin(hz)` applies only to
`on_update()` ([ADR 0011](adr/0011-wake-the-executor-on-publish.md),
[ADR 0016](adr/0016-timers-and-stop-do-not-wait.md)). One
wake-up dispatches one batch, so a busy topic cannot hold up the cycle.

`stop()` clears an atomic flag and wakes the loop through the broker's futex
word, so a 1 Hz loop stops at once. It takes no lock and can be called from any thread,
a callback or a signal handler.

### 3.4 Typed topic API and bridges

The typed layer is a thin wrapper over the broker: `Pub<T>::publish(const T&)`
wraps the payload in a type-tagged `TypedMessage<T>` and enqueues through the
same broker path; `Sub<T>` unwraps and forwards `const T&` to user code.
In-process payloads are copied, so any copyable type works, `std::string`
included ([ADR 0030](adr/0030-copyable-payloads.md)); rings and the UDP bridge
need trivially copyable types, checked at compile time. Each topic binds one
payload type hash in the broker; conflicts throw `TypeMismatchError`.

`ihrs::bridge` composes the messaging libraries into ready-made forwarding
endpoints, so no application hand-wiring is needed:

```mermaid
flowchart LR
    subgraph PROC["one process"]
        PUB["Pub&lt;Imu&gt;
/imu"] --> BROKER["Broker"]
        PUB --> SHMSINK["ShmRingTopicSink
every sample"]
        BROKER --> UDPSINK["UdpTopicSink
one datagram per message"]
        BROKER --> SUBOUT["Sub&lt;Imu&gt; (/in)"]
    end
    SHMSINK --> SHM["ring in /dev/shm"]
    SHM --> SHMSRC["ShmRingTopicSource"] --> BROKER
    UDPSINK -->|UDP| NET["network"]
    NET --> UDPSRC["UdpTopicSource"] --> BROKER
```

Each UDP datagram starts with a 16-byte header holding a hash of the type's tag; a
`UdpTopicSource<T>` drops and counts anything else
([ADR 0026](adr/0026-check-type-tags.md)).

The `bridge` app maps topics to endpoints from the command line over a
per-binary type registry (`--shm-ring-out topic:segment:Type`,
`--udp-in topic:port:Type`, ...).

The ring endpoints take a shorter path, so that a message between two processes wakes
only one thread ([ADR 0012](adr/0012-executor-waits-on-shared-memory.md)):

```mermaid
sequenceDiagram
    participant P as Publishing thread
    participant R as Shared-memory ring
    participant E as Receiving executor
    participant S as Sub&lt;T&gt; callback

    E->>E: sleep on the broker's futex word and the ring's
    P->>R: publish(): ShmRingTopicSink writes the sample
    R-->>E: wake up
    E->>R: ShmRingTopicSource reads the sample
    E->>S: run the callback on the executor's thread
```

`ShmRingTopicSink` is a direct subscriber: it runs inside `publish()`. It is also an
`EventSource` due every 100 ms, which stamps a heartbeat into the ring's header, so a reader
can tell a stuck program from a quiet one (`ShmRingTopicSource::stalled()`,
[ADR 0027](adr/0027-heartbeats-in-ring-headers.md)).
`ShmRingTopicSource` is an `EventSource`: the executor sleeps on it and serves it. Kernels
before 5.16 cannot sleep on several futexes, so there a helper thread per source wakes the
executor.

## 4. IPC: shared-memory pub/sub

`ShmRingPublisher<T>` creates a segment in `/dev/shm` that holds a ring of slots, and
removes it on destruction. Any number of `ShmRingSubscriber<T>` map it read-only.

```mermaid
flowchart LR
    subgraph SHM["/dev/shm/&lt;name&gt;"]
        HEAD["header<br/>sizes, topic and type tag, heartbeat,<br/>sample count, futex word"]
        SLOTS["slots<br/>sequence number + sample"]
    end
    PUB["publisher process<br/>one ShmRingPublisher"] -->|never waits| SHM
    SHM -->|read-only| SUB1["subscriber process"]
    SHM -->|read-only| SUB2["subscriber process"]
```

- **No locks.** A slot's sequence number is odd while the publisher writes to it, so a
  subscriber can reject a half-written sample.
- **Each subscriber has its own position**, starting with the first sample published after
  it attached. One that falls behind gets the newest sample and a count of what it lost.
- **Waiting is on a futex**, not by polling.
- **A dead publisher is noticed.** It holds a `flock()` on the segment, which the kernel
  drops when the process dies. A new publisher then replaces the segment. **A stuck one is
  noticed too**, when it beats (`ShmRingPublisher::beat()`): readers see how old the last beat
  is ([ADR 0027](adr/0027-heartbeats-in-ring-headers.md)).
- **Attaching waits**, up to a timeout, until the segment is sized and its header complete.
  Segments that other users own or can open are refused
  ([ADR 0003](adr/0003-shm-segment-attach-protocol.md)).
- **The type is checked.** A subscriber refuses a ring of another size, or another type tag:
  the type's name, plus `@<version>` when it declares `kTypeVersion`. Rings written by tools
  carry no tag and are checked by size ([ADR 0026](adr/0026-check-type-tags.md)).

Details: [design](design/shm-ring-buffer.md), [ADR 0010](adr/0010-shm-ring-buffer.md).

`list_rings()` reads the topic and type names from every ring in `/dev/shm`, and
`RawRingSubscriber` reads samples as bytes without knowing the type, and
`RawRingPublisher` writes them. The [`ihrs topic`](../apps/README.md#ihrs-topic) command
is built on these ([ADR 0013](adr/0013-find-topics-through-ring-headers.md),
[ADR 0019](adr/0019-pub-writes-rings-from-the-command-line.md)), and so is
[`ihrs bag`](../apps/README.md#ihrs-bag), which records the bytes of many rings with their
arrival times into one file and writes them back to the same rings later
([ADR 0022](adr/0022-record-rings-as-bytes.md)).

## 5. Transport layer

All outbound transports implement one interface; inbound receivers expose a
blocking `run()` that returns promptly when `stop()` is called from another
thread (implemented with `shutdown()` on the socket).

```mermaid
classDiagram
    class PacketSender {
        <<interface>>
        +connect(ip, port) bool
        +send(data) bool
        +close() void
    }

    class TcpSender
    class UdpSender

    class TcpReceiver {
        +run() void
        +stop() void
        +port() int
    }

    class UdpReceiver {
        +run() void
        +stop() void
        +port() int
    }

    PacketSender <|.. TcpSender
    PacketSender <|.. UdpSender
```

Reliability model: TCP is byte-oriented (segments may be coalesced or split —
frame the payload at the application layer), UDP is datagram-oriented (each
`send()` is one datagram, silently dropped under loss). A receiver built with port 0 binds
a free port chosen by the OS and reports it through `port()`; the tests rely on this so that
they never collide with a port already in use.

Optional transports (ZeroMQ, MQTT, WebRTC) are compiled only when their
dependencies are found; see the [guide](guides/optional-transports.md). The WebRTC classes
are experimental: not built in CI, and not covered by the 1.0 promise
([ADR 0031](adr/0031-what-1-0-keeps-stable.md)).

## 6. Algorithm library (`ihrs::algo`)

Experimental: not covered by the 1.0 promise ([ADR 0031](adr/0031-what-1-0-keeps-stable.md)),
so it may change in a minor version.

Domain modules follow the sense-think-act loop and depend only on Eigen
(header-only) plus the standard library. `cmake --install` puts the Eigen headers the
library was built with next to it, since its public types are Eigen matrices
([ADR 0020](adr/0020-install-algo-with-its-eigen.md)). The SDL2 visualizer is a separate
target, `ihrs_algo_viz`, for the examples only; it is not installed.

The sampling planners (PRM, RRT, RRT*) work in a `planning::Space`: a rectangle, an
`is_free` test and a resolution for testing edges, with a seeded random generator
([ADR 0021](adr/0021-planners-share-a-space.md)). A* works on a `GridMap`.

For ground that is not flat, `perception::ElevationMap` keeps one height per cell, averaging
3D points by their variance, and `perception::traversability()` turns it into a slope, a step
and a cost per cell, blocking what is too steep
([ADR 0023](adr/0023-elevation-map-is-a-2-5d-grid.md)). The demo robot's 3D rover uses them
([design](design/rover-3d-terrain.md)).

`perception::findBumps()` finds small objects in such a map: groups of cells standing above
the median of a ring of cells around them, no wider than 30 cm
([ADR 0025](adr/0025-find-small-objects-as-bumps.md)).
`kinematics::solveReach()` solves a 5-joint reaching arm (waist, shoulder, elbow, wrist pitch,
wrist roll) in closed form, and `reachArmPoints()` is its forward kinematics
([ADR 0024](adr/0024-solve-reaching-arm-ik-exactly.md)). The demo rover's arm collects rocks
with both ([design](design/rover-arm.md)).

```mermaid
flowchart LR
    PERCEPTION["perception\noccupancy / voxel /\nelevation grids"] --> LOCALIZATION["localization\nKalman, particle filter"]
    PERCEPTION --> PLANNING["planning\nA*, RRT, RRT*, PRM"]
    LOCALIZATION --> DECISION["decision\nFSM, MDP"]
    PLANNING --> CONTROL["control\nPID, pure pursuit, MPC"]
    KINEMATICS["kinematics\nFK / IK (2-6 DOF)"] --> CONTROL
    VIZ["simulators/viz\nSDL2 plots"] -.-> PLANNING
    VIZ -.-> CONTROL
    VIZ -.-> LOCALIZATION
```

### Launching programs

`ihrs launch` ([ADR 0028](adr/0028-launch-files.md)) starts the programs of a launch file,
each in its own process group, and runs one poll loop over their output pipes. It restarts a
program that exits with an error, is killed, or whose watched topic stalls. A topic is
stalled when its publisher is alive and its beat is older than the limit, read with
`list_rings()`. Ctrl+C sends SIGINT to every group, and SIGKILL after 3 s.

### Logging

The libraries log through `ihrs::core::log` ([ADR 0029](adr/0029-logging.md)): one line per
message on stderr, `[name] HH:MM:SS.mmm level message`, written with a single `write(2)` so
that lines from different threads stay whole. `IHRS_LOG` chooses the level (`debug`, `info`,
`warn`, `error`, `off`; default `info`) and `IHRS_NODE` the name, which `ihrs launch` sets to
each program's name in the file. The level is an atomic; the sink set with `set_sink` is
copied under a mutex and called after it is released, so no lock is held while a line is
written or a sink runs.

## 7. Threading model summary

| Component | Threads | Synchronization |
| :--- | :--- | :--- |
| `core::Broker` | any publisher thread, one spinning thread | one mutex; callbacks never run concurrently |
| `core::Executor` | caller of `spin()` blocks; `stop()` from anywhere | atomic flag + the broker's futex word |
| `ipc::ShmRing*<T>` | caller's thread; one per endpoint | lock-free; futex to sleep |
| `transport::TcpReceiver`, `UdpReceiver` | dedicated `run()` thread | atomic flag; `shutdown()` unblocks syscalls |

## 8. Build and test infrastructure

```mermaid
flowchart TD
    PRESETS["CMakePresets.json\ndebug / release / sanitize / tsan / minimal"] --> CFG["cmake --preset &lt;name&gt;"]
    CFG --> GEN["Generate build/&lt;name&gt;/"]
    GEN --> BUILD["cmake --build --preset &lt;name&gt;"]
    BUILD --> LIBS["libihrs_core, libihrs_ipc,\nlibihrs_transport, libihrs_algo\n(ihrs::bridge is header-only)"]
    BUILD --> BINS["bin/: apps, examples, tools"]
    BUILD --> TESTS["ihrs_core_tests, ihrs_ipc_tests,\nihrs_transport_tests, ihrs_bridge_tests,\nihrs_algo_tests"]
    TESTS --> CTEST["ctest --preset &lt;name&gt;"]
```

Warning policy (`cmake/IhrsWarnings.cmake`): new middleware code builds with the strict profile
(`ihrs_warnings`: conversion + old-style-cast checks); the large imported
`ihrs::algo` codebase builds with `ihrs_warnings_legacy` (`-Wall -Wextra
-Wpedantic -Wshadow`) until it is modernized.
