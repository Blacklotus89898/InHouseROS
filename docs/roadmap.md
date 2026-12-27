# Roadmap

The only list of planned work. Decisions are in [`adr/`](adr/README.md).

## Done

- [x] In-process pub/sub: bounded queue, RAII subscriptions, timers, prompt stop
- [x] Executor that wakes on messages ([ADR 0011](adr/0011-wake-the-executor-on-publish.md))
- [x] One thread wake-up per message between processes ([ADR 0012](adr/0012-executor-waits-on-shared-memory.md))
- [x] `ihrs topic list`, `top`, `echo` and `hz` for topics of other processes ([ADR 0013](adr/0013-find-topics-through-ring-headers.md))
- [x] `ihrs topic pub` to publish from the shell ([ADR 0019](adr/0019-pub-writes-rings-from-the-command-line.md))
- [x] `ihrs bag record`, `play` and `info` ([ADR 0022](adr/0022-record-rings-as-bytes.md))
- [x] Elevation map and traversability for rough ground ([ADR 0023](adr/0023-elevation-map-is-a-2-5d-grid.md))
- [x] Typed topics with compile-time payload checks
- [x] Shared-memory pub/sub with crash recovery
- [x] Lock-free shared-memory ring buffer ([design](design/shm-ring-buffer.md))
- [x] Benchmarks, with iceoryx2 and ROS 2 for comparison ([results](benchmarks.md))
- [x] TCP and UDP transports with stoppable receivers
- [x] Bridge between topics, shared memory and UDP
- [x] `cmake --install` and `find_package(InHouseROS)`
- [x] API cleanup: one typed API ([ADR 0014](adr/0014-typed-api-only.md)), one shared-memory
  transport ([ADR 0015](adr/0015-one-shared-memory-transport.md)), one naming style
- [x] CI with AddressSanitizer, UBSan and ThreadSanitizer
- [x] Type tags on rings and UDP packets ([ADR 0026](adr/0026-check-type-tags.md))
- [x] Heartbeats: a stuck publisher shows as stalled ([ADR 0027](adr/0027-heartbeats-in-ring-headers.md))
- [x] `ihrs launch`: start a robot's programs from one file, restart those that crash or
  stall ([ADR 0028](adr/0028-launch-files.md))
- [x] Logging with levels, names and timestamps ([ADR 0029](adr/0029-logging.md))

## Next, in order

1. [ ] **v1.0** once the public API is stable. The review is done
   ([design](design/v1-api.md), PRs #64–#66): transport names and byte callbacks, `Codec<T>`
   gone ([ADR 0030](adr/0030-copyable-payloads.md)), PascalCase log levels, one way to the
   default broker, `ihrs/version.hpp`, and what 1.0 keeps stable
   ([ADR 0031](adr/0031-what-1-0-keeps-stable.md)). The release itself is next.

## Later: the demo robot

The demo robot (separate repository) drives the next features; see
[the 3D rover design](design/rover-3d-terrain.md) and
[automation and RL](design/rl-and-automation.md).

1. [x] Rover on hills: mapping and planning on terrain, viewer with real and captured maps
   (demo PRs #6–#8).
2. [x] An arm on the rover, then pick-and-place ([design](design/rover-arm.md)): the arm,
   `ihrs::algo` reaching and bumps (v0.11.0), rock finding, collecting, and the collector in
   `viewer3d` with a CI test of whole pickups (demo PRs #9–#11, #13), steadier with the rocks
   from the lidar (demo PR #14: 8 runs in 10 make both pickups). Open, before lidar pickups
   go into CI: grips that miss 3 times, a rock dropped beside the bin goes unnoticed, and the
   detector sometimes loses rocks it saw from afar.
3. [x] Automation: a scenario runner for unattended experiments, then missions. The runner is
   done (demo PRs #21, #22): worlds drawn from a seed, `scenario` writes one CSV row a run,
   `sweep.sh` runs many seeds. The first sweep's misses led to fixes (demo PR #23: waypoints
   inside a rock's margin, the ground check); seeds 1–50 now reach the end 50 of 50, and a
   nightly job sweeps 20 worlds (demo PR #24). Missions are done too (demo PRs #29, #30): a
   text file of steps (`drive_to`, `pick`, `wait`, `return`) that `mission` works through in
   place of the route, with status, pause/resume/abort and simple recovery (skip a failed
   pick, fail on tipping or a time limit); scenarios run them. The tour mission on seeds 1–20:
   done 20 of 20. Placing came after (demo PRs #32, #33): `/carry` picks a rock and sets it
   down at a spot, and a mission step `carry nearest to x y` uses it; on seeds 1–20 with the
   truth, both rocks of a two-carry mission were set down in 12 of 20 worlds (the misses are
   pickups that cannot line up, and spots blocked on drawn worlds). Not yet: `scan`, backing
   off to replan, branches.
4. [x] RL for one narrow job (rough-ground driving first), trained outside InHouseROS. Done in
   the demo (PRs #25–#28): a Gymnasium environment on the worlds `sim3d` exports, PPO for 15
   minutes on a laptop, the network as plain numbers run in C++ by `rl_driver` (`driver=rl`).
   Seeds 1–50, sensors: 50 of 50 reached like the controller, median 41.2 s against 49.0 s,
   worst tilt 13.5° against 24.5°. Lesson: train on inputs shaped as the stack sends them
   (the planners' sparse paths had to be resampled to the training's 0.1 m).

## Toward industry use

Most valuable first; ticked items are done:

1. [x] A type name and version in every ring header and UDP packet, checked when a reader
   connects ([ADR 0026](adr/0026-check-type-tags.md)).
2. [x] Fix the `mux` start-up race ("segment smaller than expected", seen once in the demo's
   CI): a reader attaching while its publisher sized the segment.
   Heartbeats: a stuck publisher shows as stalled
   ([ADR 0027](adr/0027-heartbeats-in-ring-headers.md)).
3. [x] A sanitizer job in the demo's CI: every test under ASan and UBSan, failing on any
   report ([demo #17](https://github.com/Blacklotus89898/ihrs-demo-robot/pull/17)).
4. [x] A launch file and supervisor in place of the demos' shell scripts: `ihrs launch`, with
   restart rules and settings ([design](design/launch.md), [ADR 0028](adr/0028-launch-files.md)).
   The demo runs from launch files
   ([demo #18](https://github.com/Blacklotus89898/ihrs-demo-robot/pull/18)).
5. [x] Logging with levels, node names and timestamps instead of `printf`
   ([design](design/logging.md), [ADR 0029](adr/0029-logging.md)). The demo moves to it in
   its own PR.

Further off: message schemas with generated code (other languages, readable old
recordings), packages (deb, Conan or vcpkg), an e-stop topic every motion node obeys,
authentication on network transports, hardware drivers, and speed tracking in CI.

## Known gaps

- `QoS::depth` sets the size of shared-memory rings only; in-process topics and the
  other bridges ignore it.
- The ring buffer is tested on x86-64 and ARM64, but its speed was only measured on x86-64.
- Subscribers inside one process do not get samples published before they subscribed. Ring
  readers can ask for the latest one.
- Type tags check names and versions, not fields: a changed layout under the same name and
  version is not noticed. Rings written by tools are checked by size only.
- `ihrs topic` sees shared-memory rings only, not topics that stay inside one process.
- Heartbeats come from programs that publish through `ShmRingTopicSink` with an executor;
  only `ihrs launch` (`watch`) acts on a stall.
- `ihrs::algo` has tests for math, PID, the occupancy grid, the planners, the elevation map,
  traversability, bumps and the reaching arm only, and uses relaxed warnings. `Arm3D` and
  `SixLinkArm` have no tests.
- CI does not build the ZeroMQ, MQTT or WebRTC code.

## Not planned

Services, parameters and a transform tree: they would turn this into a smaller ROS
without a use case to justify them.
