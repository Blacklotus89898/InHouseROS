# Roadmap

The only list of planned work. Decisions are in [`adr/`](adr/README.md).

## Done

- [x] In-process pub/sub: bounded queue, RAII subscriptions, timers, prompt stop
- [x] Typed topics with compile-time payload checks
- [x] Shared-memory pub/sub with crash recovery
- [x] TCP and UDP transports with stoppable receivers
- [x] Bridge between topics, shared memory and UDP
- [x] CI with AddressSanitizer, UBSan and ThreadSanitizer

## Next, in order

1. [ ] **Benchmarks.** Measure v1 shared memory, in-process and UDP latency and
   throughput; compare with ROS 2 and iceoryx2. No performance claim goes in the
   docs before this.
2. [ ] **SHM v2 ring buffer.** See the [design](design/shm-ring-buffer.md) and
   [ADR 0010](adr/0010-shm-ring-buffer.md).
3. [ ] **Topic discovery and an `ihrs topic` command** to list and echo topics
   from another process.
4. [ ] **API cleanup.** Remove the string shared-memory classes and the untyped
   `Publisher`/`Subscriber`; use one naming style; add install and export rules.
5. [ ] **v1.0** once the public API is stable.

## Known gaps

- `QoS::depth` is accepted but nothing enforces it.
- SHM segments and UDP packets carry no type or version tag; both ends must agree
  on the struct.
- The string shared-memory classes install process-wide signal handlers.
- `ihrs::algo` has tests for math and PID only, and uses relaxed warnings.
- CI does not build the ZeroMQ, MQTT or WebRTC code.

## Not planned

Services, parameters and a transform tree: they would turn this into a smaller ROS
without a use case to justify them.
