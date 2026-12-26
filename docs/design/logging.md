# Logging

Status: accepted (2026-12-26, [ADR 0029](../adr/0029-logging.md)). Roadmap: "Toward industry use", item 5.

## Why

The libraries and the demo print with `std::cout`, `std::cerr` and `printf`, each in its own
format (`[TCPReceiver] Client connected`, `[FSM] Entering: X`, `ihrs::bridge: ...`). Nothing
says how serious a line is or when it happened, and a program that embeds the libraries
cannot quiet them. Long unattended runs (the scenario runner, then RL) need lines that can be
filtered and read afterwards.

## Goals

- One line format for the libraries and the demo: time, level, program name, message.
- Levels `debug`, `info`, `warn`, `error`, chosen at run time with `IHRS_LOG`.
- The libraries print only through it, so an embedding program can quiet them or take the
  lines itself.
- Safe from any thread; a line is never cut by another thread's line.

## Non-goals

- A `/log` topic and an `ihrs log` tool (approach B below): later, when the scenario runner
  needs it. The sink hook below is where it will plug in.
- Log files, rotation, structured (JSON) output: stderr goes wherever the caller sends it
  (`ihrs launch`, a pipe, a file).
- Changing what a program prints as its output: usage text, the arbiter's decision panel and
  `ihrs` tool output stay plain.

## Approaches

- **A. stderr only (chosen).** A small `ihrs::core` log with levels, names and timestamps,
  written to stderr. `ihrs launch`, pipes and files already collect stderr. Small, no new
  mechanism.
- **B. stderr and a `/log` shared-memory topic.** `ihrs log` would watch every program live
  and `ihrs bag record /log` would keep the lines with a run. About twice the work, a ring
  per program, a new tool. Deferred until the scenario runner needs it.

The user picked A.

## Design

### The line

```
[sim3d] 04:12:03.120 info  speed x8
[astar] 04:12:03.452 warn  no path to (6.0, 0.0)
```

- `[name] ` first, the same prefix `ihrs launch` gives a program's output, so lines look the
  same with or without `launch`. `launch` does not add a second prefix to a line that already
  starts with its program's `[name] `.
- Local wall-clock time to the millisecond (`HH:MM:SS.mmm`), not simulated time: the
  libraries do not know about `/clock`. (My call: no date, to keep lines short; a run that
  crosses midnight shows the wrap.)
- The level padded to 5 characters, then the message. No trailing newline is needed in the
  message; one is added.

### The name

`IHRS_NODE` if set, otherwise the program's name (`program_invocation_short_name`).
`ihrs launch` sets `IHRS_NODE` to each program's name in the file, so the four
`path_planner` instances log as `astar`, `prm`, `rrt` and `rrtstar`. A program can also set
it with `ihrs::core::log::set_name`.

### The API (`include/ihrs/core/log.hpp`)

- `enum class Level { debug, info, warn, error, off };`
- `void debug(const char* format, ...)`, `info`, `warn`, `error`: printf-style, checked by
  the compiler (`__attribute__((format(printf, 1, 2)))`). `std::format` needs GCC 13, and the
  floor is GCC 11.
- `bool enabled(Level)`: to skip building an expensive message.
- `void set_level(Level)`, `Level level()`: start value from `IHRS_LOG`
  (`debug|info|warn|error|off`, default `info`; an unknown value warns once and keeps `info`).
- `void set_name(std::string)`.
- `void set_sink(std::function<void(const Record&)>)`: replaces the stderr writer (an empty
  function restores it). `Record{Level level; std::string_view name; std::chrono::system_clock::time_point time; std::string_view text;}`.
  For tests, for programs that embed the libraries, and later for `/log`.

### Threads and safety

- A line is formatted into one buffer and written with one `write(2)` call, so lines from
  different threads do not mix (stderr pipes keep writes under 4 KiB whole). No lock is held
  while writing.
- The level is an atomic. The sink is a `shared_ptr` swapped under a mutex; a log call copies
  it under the mutex and calls it after releasing it, so no lock is held across the callback.
- Messages longer than 4 KiB are cut, ending in `...`.

### What moves to it

- InHouseROS libraries: the TCP and UDP receivers (connected, disconnected, accept failed),
  the UDP bridge (dropping datagrams of the wrong type: `warn`), the FSM (unknown state:
  `error`; entering a state: `debug`), the WebRTC caller and callee (compiled when its
  dependency is found).
- `ihrs launch`'s own lines stay `launch: ...` on its stderr, unchanged.
- The demo, in its own PR after a release: event lines (`mux` source changes, `sim3d`
  speed, collector steps, rock detector, planners' warnings, errors) move to the log; usage
  text and the arbiter's decision panel stay plain output, and `watch.sh` keeps working.

### Tests

- `tests/core/test_log.cpp`: the line format (with a sink and with stderr through a pipe),
  levels filter, `IHRS_LOG` parsing including a bad value, `IHRS_NODE` and `set_name`, a
  message over 4 KiB, and lines from 8 threads arriving whole (also under tsan).
- `ihrs launch`: a program logging through it shows one `[name] ` prefix, and gets
  `IHRS_NODE`.

## Left to the builder

File split inside `libs/core/src/`, exact wording of the converted library messages, and
which demo lines are `info` versus `debug`.
