# Architecture Decision Records

One short file per design decision. Copy [`0000-template.md`](0000-template.md),
take the next number and add a row here. An accepted ADR is not rewritten: to
change a decision, write a new ADR and mark the old one superseded.

| ADR | Decision | Status |
| :-- | :--- | :--- |
| [0001](0001-cancel-queued-tasks-on-unsubscribe.md) | Cancel queued broker tasks on unsubscribe | Accepted |
| [0002](0002-one-udp-datagram-per-message.md) | Send one UDP datagram per message, no length prefix | Accepted |
| [0003](0003-shm-segment-attach-protocol.md) | RAII `ShmSegment` with a bounded attach protocol | Accepted |
| [0004](0004-context-owns-the-broker.md) | Let a `Context` own the broker, with a global default | Accepted |
| [0005](0005-queue-on-publish-dispatch-on-one-thread.md) | Queue on publish, dispatch on one thread, drop the oldest when full | Accepted |
| [0006](0006-trivially-copyable-or-codec.md) | Require payloads to be trivially copyable or to have a `Codec<T>` | Superseded by 0030 |
| [0007](0007-bind-each-topic-to-one-type.md) | Bind each topic to one payload type by hash | Accepted |
| [0008](0008-robust-shared-mutexes.md) | Guard shared memory with robust process-shared mutexes | Superseded by 0015 |
| [0009](0009-optional-dependencies-compile-out.md) | Keep dependencies optional and compile them out when missing | Accepted |
| [0010](0010-shm-ring-buffer.md) | Add a lock-free ring buffer for shared memory | Accepted |
| [0011](0011-wake-the-executor-on-publish.md) | Wake the executor when a message is published | Accepted |
| [0012](0012-executor-waits-on-shared-memory.md) | Let the executor sleep on shared memory directly | Accepted |
| [0013](0013-find-topics-through-ring-headers.md) | Find topics by reading the headers of shared-memory rings | Accepted |
| [0014](0014-typed-api-only.md) | Keep one typed API and remove the string and untyped ones | Accepted |
| [0015](0015-one-shared-memory-transport.md) | Keep the ring as the only shared-memory transport | Accepted |
| [0016](0016-timers-and-stop-do-not-wait.md) | Run timers on their own schedule, and let signal handlers call `stop()` | Accepted |
| [0017](0017-sources-wait-for-their-publisher.md) | Let ring sources start before their publisher | Accepted |
| [0018](0018-readers-choose-where-to-start.md) | Let ring readers start with the latest sample | Accepted |
| [0019](0019-pub-writes-rings-from-the-command-line.md) | Let `ihrs topic pub` write rings without a C++ type | Accepted |
| [0020](0020-install-algo-with-its-eigen.md) | Install `ihrs::algo` with the Eigen headers it was built with | Accepted |
| [0021](0021-planners-share-a-space.md) | Give the sampling planners one `Space`: bounds, a free-point test and a resolution | Accepted |
| [0022](0022-record-rings-as-bytes.md) | Record topics as ring bytes in a file of our own | Accepted |
| [0023](0023-elevation-map-is-a-2-5d-grid.md) | Map the ground as one height per cell, averaged by variance | Accepted |
| [0024](0024-solve-reaching-arm-ik-exactly.md) | Solve the reaching arm's IK exactly | Accepted |
| [0025](0025-find-small-objects-as-bumps.md) | Find small objects as bumps in the height map | Accepted |
| [0026](0026-check-type-tags.md) | Check a type tag when a reader connects | Accepted |
| [0027](0027-heartbeats-in-ring-headers.md) | Put the publisher's heartbeat in its ring's header | Accepted |
| [0028](0028-launch-files.md) | Start a robot's programs from a launch file with `ihrs launch` | Accepted |
| [0029](0029-logging.md) | Log through `ihrs::core::log`, one line per message on stderr | Accepted |
| [0030](0030-copyable-payloads.md) | Let in-process topics carry any copyable type, and drop `Codec<T>` | Accepted |
| [0031](0031-what-1-0-keeps-stable.md) | Keep the messaging libraries, the tool and the formats stable from 1.0 | Accepted |

ADRs 0004–0009 record decisions made in September 2026 and were written down
later, so their dates are older than 0001–0003.
