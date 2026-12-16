# Roadmap

The only list of planned work. Decisions are in [`adr/`](adr/README.md).

## Done

- [x] In-process pub/sub: bounded queue, RAII subscriptions, timers, prompt stop
- [x] Executor that wakes on messages ([ADR 0011](adr/0011-wake-the-executor-on-publish.md))
- [x] One thread wake-up per message between processes ([ADR 0012](adr/0012-executor-waits-on-shared-memory.md))
- [x] `ihrs topic list`, `echo` and `hz` for topics of other processes ([ADR 0013](adr/0013-find-topics-through-ring-headers.md))
- [x] Typed topics with compile-time payload checks
- [x] Shared-memory pub/sub with crash recovery
- [x] Lock-free shared-memory ring buffer ([design](design/shm-ring-buffer.md))
- [x] Benchmarks, with iceoryx2 and ROS 2 for comparison ([results](benchmarks.md))
- [x] TCP and UDP transports with stoppable receivers
- [x] Bridge between topics, shared memory and UDP
- [x] CI with AddressSanitizer, UBSan and ThreadSanitizer

## Next, in order

1. [ ] **API cleanup.** Remove the string shared-memory classes and the untyped
   `Publisher`/`Subscriber`; decide whether the ring replaces `GenericSHM*`; use one naming style; add install and export rules.
2. [ ] **v1.0** once the public API is stable.

## Known gaps

- `QoS::depth` sets the size of shared-memory rings only; in-process topics and the
  other bridges ignore it.
- The ring buffer has only been tested on x86-64.
- UDP packets and latest-value segments carry no type or version tag. Rings check the
  element size only; their type name is for display.
- `ihrs topic` sees shared-memory rings only, not topics that stay inside one process.
- The string shared-memory classes install process-wide signal handlers.
- `ihrs::algo` has tests for math and PID only, and uses relaxed warnings.
- CI does not build the ZeroMQ, MQTT or WebRTC code.

## Not planned

Services, parameters and a transform tree: they would turn this into a smaller ROS
without a use case to justify them.
