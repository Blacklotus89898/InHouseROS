# AGENTS.md — InHouseROS

Guide for any coding agent (Claude Code, Codex, Cursor, Copilot, Gemini…) and human contributor.

## What this is

A lightweight, ground-up alternative to ROS in modern C++20: in-process pub/sub
(`ihrs::core`), POSIX shared-memory IPC (`ihrs::ipc`), TCP/UDP (+ optional ZMQ/MQTT/WebRTC)
transports (`ihrs::transport`), a typed bridge (`ihrs::bridge`) and a robotics algorithm
library (`ihrs::algo`). Linux only. Also a learning codebase, so clarity beats cleverness.

Read first: `README.md`, `docs/architecture.md` (how it works today), `docs/adr/` (why) and
`docs/roadmap.md` (what is next). `docs/history/` is not maintained: never treat it as current.

## Commands

```bash
git submodule update --init          # Eigen (libs/algo/third_party/Eigen)
cmake --preset debug && cmake --build --preset debug -j
ctest --preset debug --output-on-failure
cmake --preset sanitize && cmake --build --preset sanitize -j && ctest --preset sanitize --output-on-failure
cmake --preset tsan     && cmake --build --preset tsan -j     && ctest --preset tsan --output-on-failure
cmake --preset minimal  && cmake --build --preset minimal -j   # no optional deps
clang-format -i <files>              # .clang-format: LLVM-based, C++20, 100 cols, 4-space indent
```

Presets: `debug`, `release`, `sanitize` (ASan/UBSan), `tsan` (ThreadSanitizer), `minimal`. Output: `build/<preset>/{bin,lib}`.
CI (`.github/workflows/ci.yml`) builds and tests every preset on Ubuntu
with GCC, plus ARM64 (release, tsan) and Clang (release, sanitize).
On Windows, build inside WSL (Ubuntu-22.04): POSIX SHM and pthreads are required.

## Layout

```
libs/core/        Node, Executor, Broker, topics            → ihrs::core
libs/ipc/         POSIX shared-memory pub/sub                → ihrs::ipc
libs/transport/   TCP/UDP, optional WebRTC target             → ihrs::transport
libs/bridge/      typed SHM ↔ core ↔ UDP bridge (header-only) → ihrs::bridge
libs/algo/        algorithms (+ Eigen, SDL2 viz)              → ihrs::algo
apps/             tools/ and demos/<lib>/; one .cpp per executable, same name
bench/            ihrs_bench, plus iceoryx2 (Rust) and ROS 2 comparisons, built separately
tests/<lib>/      GTest unit tests, mirrored per library
cmake/            shared CMake helpers (warning profiles)
docs/             architecture, adr/, roadmap, design/, guides/, history/
archive/          preserved experiments — NOT built, don't modify or depend on it
```

Each library has `include/ihrs/<lib>/…` (public headers) and `src/`.

## Non-negotiables

- **C++20, no new mandatory dependencies.** Optional deps must be detected in CMake and
  compiled out cleanly (the `minimal` preset must keep building).
- **Shared memory must stay crash-safe:** no locks shared between processes; never hold
  a lock across a callback; unlink/cleanup paths tested.
- **Threads stop promptly:** executors/receivers must be stoppable (no unbounded blocking calls);
  RAII for subscriptions, sockets and SHM segments.
- **Sanitizers are green** — `sanitize` (leaks, UB, memory errors) and `tsan` (data races).
  Bugs found by a sanitizer get a regression test that fails without the fix.
- **Names:** `PascalCase` types, `snake_case` functions and variables, `member_` for private
  members, `kConstant`. `ihrs::algo` still mixes styles; match the file you are in there.
- Public headers under `include/ihrs/<lib>/`; no `using namespace` in headers.

## Adding a feature

1. Branch `feat/<topic>`. For a large change, write the design in `docs/design/` first; record
   each design decision as an ADR in `docs/adr/` (copy `0000-template.md`).
2. Put the code in the owning library (public API in `include/ihrs/<lib>/`), add GTest cases in
   `tests/<lib>/`, register them in `tests/CMakeLists.txt`.
3. Executables go in `apps/tools/` or `apps/demos/<lib>/`, are added with `ihrs_add_app` in
   `apps/CMakeLists.txt`, and get a row in `apps/README.md`.
4. New optional dependency: `find_package` guarded by an option, feature compiled out when absent.
5. `clang-format`, then debug + sanitize + tsan builds and ctest green → PR with a conventional
   title (`feat:`, `fix:`, `docs:`, `chore:`) and a short "why" in the body. Update
   `docs/architecture.md` if behaviour changed, and tick `docs/roadmap.md` when an item is done.
