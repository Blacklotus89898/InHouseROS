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
        +spinOnce() void
        +pendingCount() size_t
        +droppedCount() size_t
        -subscribers_ : map
        -queue_ : deque of tasks
        -max_pending_ : size_t
    }

    class Publisher {
        +publish(MessagePtr) void
        +topic() string
    }

    class Subscriber {
        +Subscriber(topic, cb)
        -token_ : Token
        -unsubscribe on destruction
    }

    class Executor {
        +addNode(Node*) void
        +spin(hz) void
        +addTimer(period, cb) TimerId
        +stop() void
    }

    class Node {
        <<abstract>>
        +onInit() void
        +onUpdate(dt) void
    }

    Message <|-- Pose2DMsg : user defined
    Publisher --> Broker : enqueue
    Subscriber --> Broker : register and remove
    Broker o-- Message : shared_ptr queue
    Executor --> Broker : spinOnce
    Executor o-- Node : raw pointer
```

Key decisions:

| Decision | Rationale |
| :--- | :--- |
| Broker is owned by a `Context` | `Context::global()` preserves the simple default; local contexts give isolation and DI for tests |
| RAII `Subscriber` with tokens | Destroying a subscriber can never leave a dangling callback |
| Bounded queue, drop-oldest | A slow consumer can never block a high-rate publisher; drops are observable via `droppedCount()` |
| Callbacks run in `spinOnce()` | Single-threaded execution per process — no callback races, like ROS 1 spin model |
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
    Note over Q: if full: drop oldest,<br/>droppedCount()++
    B-->>P: return (non-blocking)

    B-->>E: wake up
    E->>B: spinOnce()
    B->>B: lock, swap(queue_, local)
    B->>S: run callbacks (oldest first)
    E->>E: if a cycle is due: Node::onUpdate(dt) for each node
```

### 3.3 Executor cycle

```mermaid
flowchart LR
    D{"sleep until\nmessage, cycle or stop()"}
    D -- "cycle due" --> T["run due timers"]
    T --> B["Broker::spinOnce()\ndispatch messages"]
    B --> C["Node::onUpdate(dt)\nfor every node"]
    C --> D
    D -- "message" --> M["Broker::spinOnce()\ndispatch messages"]
    M --> D
    D -- "stop()" --> E["return"]
```

Messages are dispatched as they arrive; the rate given to `spin(hz)` applies only to
timers and `onUpdate()` ([ADR 0011](adr/0011-wake-the-executor-on-publish.md)). One
wake-up dispatches one batch, so a busy topic cannot hold up the cycle.

`stop()` clears an atomic flag and wakes the loop through the broker's futex
word, so a 1 Hz loop stops at once. It can be called from any thread, including
from inside a callback.

### 3.4 Typed topic API and bridges

The typed layer is a thin wrapper over the broker: `Pub<T>::publish(const T&)`
wraps the payload in a type-tagged `TypedMessage<T>` and enqueues through the
same broker path; `Sub<T>` unwraps and forwards `const T&` to user code.
Payload types must be trivially copyable (auto memcpy codec) or provide a
`Codec<T>` specialization — enforced at compile time. Each topic binds one
payload type hash in the broker; conflicts throw `TypeMismatchError`.

`ihrs::bridge` composes the messaging libraries into ready-made forwarding
endpoints, so no application hand-wiring is needed:

```mermaid
flowchart LR
    subgraph PROC["one process"]
        PUB["Pub&lt;Imu&gt;
/imu"] --> BROKER["Broker"]
        BROKER --> SUB1["Sub&lt;Imu&gt;"]
        SUB1 --> SHMSINK["ShmTopicSink
latest-value"]
        SUB1 --> UDPSINK["UdpTopicSink
one datagram per message"]
        BROKER --> SUBOUT["Sub&lt;Imu&gt; (/in)"]
    end
    SHMSINK --> SHM["/dev/shm segment"]
    SHM --> SHMSRC["ShmTopicSource"] --> BROKER
    UDPSINK -->|UDP| NET["network"]
    NET --> UDPSRC["UdpTopicSource"] --> BROKER
```

The `bridge` app maps topics to endpoints from the command line over a
per-binary type registry (`--shm-out topic:segment:Type`,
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

`ShmRingTopicSink` is a direct subscriber: it runs inside `publish()`.
`ShmRingTopicSource` is an `EventSource`: the executor sleeps on it and serves it. Kernels
before 5.16 cannot sleep on several futexes, so there a helper thread per source wakes the
executor.

## 4. IPC: shared-memory pub/sub

### 4.1 Segment layout

The first publisher for a name creates the segment (`shm_open` + `ftruncate`)
and initializes a `PTHREAD_PROCESS_SHARED` mutex; it unlinks the segment on
destruction. Subscribers attach read-write and wait, up to a timeout, for the
segment to be sized and the `initialized` flag to be set
([ADR 0003](adr/0003-shm-segment-attach-protocol.md)).

```mermaid
flowchart LR
    subgraph SHM["POSIX shared memory segment (/dev/shm/&lt;name&gt;)"]
        MUTEX["pthread_mutex_t\nprocess-shared"]
        INIT["atomic&lt;bool&gt;\ninitialized"]
        MSG["char message[...]\nlatest payload"]
    end

    subgraph PUB["Publisher process"]
        PRUN["run():\nlock → write → unlock → sleep(1/rate)"]
    end

    subgraph SUB["Subscriber process"]
        SRUN["run():\nlock → read → unlock → callback → sleep(1/rate)"]
    end

    PRUN -- "guard" --> MUTEX
    SRUN -- "guard" --> MUTEX
    INIT -- "gate before first read" --> SRUN
    MSG --> SRUN
```

### 4.2 Typed API (`GenericSHMPublisher<T>` / `GenericSHMSubscriber<T>`)

```mermaid
sequenceDiagram
    participant P as GenericSHMPublisher<T>
    participant S as GenericSHMSubscriber<T>
    Note over P,S: same segment, created by P
    P->>P: shm_open(O_CREAT|O_EXCL), ftruncate,<br/>init process-shared mutex
    P->>P: initialized = true
    S->>S: shm_open(O_RDWR), mmap
    S->>S: wait until initialized (bounded)
    loop at rate Hz until stop()
        P->>P: lock, memcpy payload, unlock
        S->>S: lock, memcpy payload, unlock, callback(msg)
    end
    P->>P: destructor: munmap + shm_unlink
    S->>S: destructor: munmap only
```

Robustness: all segments use `PTHREAD_MUTEX_ROBUST`. If an owner dies
while holding the lock, the next locker gets `EOWNERDEAD`, marks the mutex
consistent, and recovers: publishers overwrite the payload (torn data is
replaced); subscribers skip the possibly-torn sample and wait for a fresh
publish.

Current limits: the segment stores only the latest message, nobody notices when a
publisher is gone, and `run()` polls at a fixed rate.

### 4.3 Ring buffer (`ShmRingPublisher<T>` / `ShmRingSubscriber<T>`)

The ring removes those limits. One publisher writes numbered samples into a ring of
slots without locks; any number of subscribers read it through read-only mappings,
each at its own position, and sleep on a futex when there is nothing new. A
subscriber that falls behind gets the newest sample and a count of what it lost. The
publisher's `flock()` on the segment shows whether it is alive. Details:
[design](design/shm-ring-buffer.md), [ADR 0010](adr/0010-shm-ring-buffer.md).

The header also holds the topic name and the type name. `list_rings()` reads them from
every ring in `/dev/shm`, and `RawRingSubscriber` reads samples as bytes without knowing
the type. The [`ihrs topic`](../apps/README.md#ihrs-topic) command is built on these two
([ADR 0013](adr/0013-find-topics-through-ring-headers.md)).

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

    class TCPSender
    class UDPSender

    class TCPReceiver {
        +run() void
        +stop() void
    }

    class UDPReceiver {
        +run() void
        +stop() void
    }

    PacketSender <|.. TCPSender
    PacketSender <|.. UDPSender
```

Reliability model: TCP is byte-oriented (segments may be coalesced or split —
frame the payload at the application layer), UDP is datagram-oriented (each
`send()` is one datagram, silently dropped under loss).

Optional transports (ZeroMQ, MQTT, WebRTC) are compiled only when their
dependencies are found; see the [guide](guides/optional-transports.md).

## 6. Algorithm library (`ihrs::algo`)

Domain modules follow the sense-think-act loop and depend only on Eigen
(header-only) plus the standard library; the SDL2 visualizer is optional and
private to the library.

```mermaid
flowchart LR
    PERCEPTION["perception\noccupancy / voxel grids"] --> LOCALIZATION["localization\nKalman, particle filter"]
    PERCEPTION --> PLANNING["planning\nA*, RRT, RRT*, PRM"]
    LOCALIZATION --> DECISION["decision\nFSM, MDP"]
    PLANNING --> CONTROL["control\nPID, pure pursuit, MPC"]
    KINEMATICS["kinematics\nFK / IK (2-6 DOF)"] --> CONTROL
    VIZ["simulators/viz\nSDL2 plots"] -.-> PLANNING
    VIZ -.-> CONTROL
    VIZ -.-> LOCALIZATION
```

## 7. Threading model summary

| Component | Threads | Synchronization |
| :--- | :--- | :--- |
| `core::Broker` | any publisher thread, one spinning thread | one mutex; callbacks never run concurrently |
| `core::Executor` | caller of `spin()` blocks; `stop()` from anywhere | atomic flag + the broker's futex word |
| `ipc::SharedMemory*` | one `run()` thread per process | process-shared `pthread_mutex_t` |
| `ipc::GenericSHM<T>` | one `run()` thread per instance | process-shared `pthread_mutex_t` |
| `ipc::ShmRing*<T>` | caller's thread; one per endpoint | lock-free; futex to sleep |
| `transport::TCP/UDPReceiver` | dedicated `run()` thread | atomic flag; `shutdown()` unblocks syscalls |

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
