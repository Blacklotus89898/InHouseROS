# InHouseROS

[![CI](https://github.com/Blacklotus89898/InHouseROS/actions/workflows/ci.yml/badge.svg)](https://github.com/Blacklotus89898/InHouseROS/actions/workflows/ci.yml)
[![release](https://img.shields.io/github/v/release/Blacklotus89898/InHouseROS)](https://github.com/Blacklotus89898/InHouseROS/releases)
![Language](https://img.shields.io/badge/language-C%2B%2B20-blue.svg)
![Platform](https://img.shields.io/badge/platform-Linux-lightgrey.svg)
![License](https://img.shields.io/badge/license-MIT-green.svg)

**A small robotics middleware written from scratch in C++20.** Nodes publish and
subscribe to typed topics inside a process, across processes through shared memory,
and across machines through UDP. A library of planning, control and localization
algorithms sits alongside it.

The middleware needs only pthreads and POSIX. The project exists to learn how
systems like ROS work by building one, so the code favours clarity.

## Highlights

- **Typed topics.** Publishing an unsafe type does not compile, and connecting two
  different types to one topic fails at start-up, also between processes and over UDP,
  where each message type carries a name and version.
- **Crash-safe shared memory.** If a publisher dies while writing, subscribers never see
  the half-written sample, and they are told that it is gone. A publisher that is alive but
  stuck shows as stalled.
- **Launch files.** `ihrs launch` starts a robot's programs from one file, and restarts
  those that crash or stall.
- **One log.** Levels, program names and timestamps on stderr, chosen with `IHRS_LOG`.
- **Clean shutdown.** Executors and socket receivers can be stopped from another
  thread, even while waiting.
- **Checked in CI** with AddressSanitizer, UBSan and ThreadSanitizer.
- **Written decisions.** Each design choice has a short
  [decision record](docs/adr/README.md) with the alternatives.

## See it in use

![A simulated robot drives around a square. Its controller is killed halfway, the robot stops, and it carries on once the controller is restarted.](docs/images/demo-robot.gif)

The [demo robot](https://github.com/Blacklotus89898/ihrs-demo-robot) is a separate
repository that uses the installed library. Its simulator, controller, planner and viewer
are four programs that start in any order. Here the controller is killed with `kill -9`
and started again.
It also has a 3D rover on hills, simulated by MuJoCo, that maps the terrain with a lidar,
plans around a ridge with four planners, and finds loose rocks and collects them with its
arm. Its [quick start](https://github.com/Blacklotus89898/ihrs-demo-robot#quick-start) builds
this library and runs either robot.

## Example

```cpp
#include <ihrs/core/context.hpp>
#include <ihrs/core/executor.hpp>
#include <ihrs/core/typed.hpp>

#include <iostream>

struct Pose { double x, y, theta; };

int main() {
    ihrs::core::Context ctx;
    auto node = ctx.create_node("demo");

    auto sub = node.create_subscriber<Pose>("/odom", [](const Pose& p) {
        std::cout << "x=" << p.x << "\n";
    });
    auto pub = node.create_publisher<Pose>("/odom");

    ihrs::core::Executor exec(ctx);
    const auto timer = exec.add_timer(std::chrono::milliseconds(100), [&] {
        pub->publish({1.0, 2.0, 0.0});
    });
    (void)timer;       // id, only needed to cancel
    exec.spin(100.0);  // rate of Node::on_update() in Hz; blocks until stop()
}
```

## Build and run

You need Linux, GCC 11+ or Clang 14+, CMake 3.21+ and make. SDL2 is optional and
enables the algorithm visualizers.

```bash
git clone --recurse-submodules https://github.com/Blacklotus89898/InHouseROS.git
cd InHouseROS
cmake --preset debug
cmake --build --preset debug -j
ctest --preset debug
```

Then try a demo:

```bash
./build/debug/bin/odometry_node      # pub/sub inside one process

./build/debug/bin/shm_publisher      # shared memory, terminal 1
./build/debug/bin/shm_subscriber     # terminal 2
```

All demos are listed in [`apps/`](apps/README.md). Other presets: `release`,
`sanitize`, `tsan` and `minimal` (no apps or optional dependencies).

## Use it in your project

```bash
cmake --preset release && cmake --build --preset release -j
cmake --install build/release --prefix ~/.local   # or any other folder
```

```cmake
find_package(InHouseROS REQUIRED)   # with -DCMAKE_PREFIX_PATH=$HOME/.local
target_link_libraries(my_robot PRIVATE ihrs::bridge)
```

This installs `ihrs::core`, `ihrs::ipc`, `ihrs::transport`, `ihrs::bridge`, `ihrs::algo`
(with the Eigen headers it uses) and the `ihrs` tool, but not the optional transports.

## How it fits together

```mermaid
flowchart TD
    APPS["apps: tools and demos"] --> BRIDGE["ihrs::bridge<br/>connects topics to SHM and UDP"]
    APPS --> ALGO["ihrs::algo<br/>planning, control, localization"]
    BRIDGE --> CORE["ihrs::core<br/>topics, executor"]
    BRIDGE --> IPC["ihrs::ipc<br/>shared memory"]
    BRIDGE --> TRANSPORT["ihrs::transport<br/>TCP, UDP, optional WebRTC"]
```

| Path | Contents |
| :--- | :--- |
| [`libs/core`](libs/core/README.md) | Topics, broker, executor, timers |
| [`libs/ipc`](libs/ipc/README.md) | Shared-memory publisher and subscriber |
| [`libs/transport`](libs/transport/README.md) | TCP, UDP and optional WebRTC |
| [`libs/bridge`](libs/bridge/README.md) | Forwards topics to and from shared memory and UDP |
| [`libs/algo`](libs/algo/README.md) | A*, RRT, PID, MPC, Kalman and particle filters, arm kinematics, and more |
| [`apps`](apps/README.md) | The `ihrs topic` and `ihrs bag` commands, the `bridge` tool, and the demos |
| `bench` | [Benchmarks](docs/benchmarks.md) |
| `tests` | GoogleTest suites, one folder per library |
| [`docs`](docs/README.md) | Architecture, decisions, roadmap |
| [`archive`](archive/README.md) | Old experiments, not built |

## Status

From 1.0, `ihrs::core`, `ihrs::ipc`, `ihrs::transport`, `ihrs::bridge`, the `ihrs` tool,
launch files and the formats between programs change only in a new major version
([ADR 0031](docs/adr/0031-what-1-0-keeps-stable.md)); `find_package(InHouseROS 1.0)` accepts
any later 1.x. `ihrs::algo` and the WebRTC classes are experimental and may change in a minor
version. `ihrs/version.hpp` gives the version a program was built with. The
[roadmap](docs/roadmap.md) lists what is next and the known gaps.

## Contributing

Start with [AGENTS.md](AGENTS.md): commands, layout, rules and workflow, for people
and coding agents alike.

## License

MIT, see [LICENSE](LICENSE).
