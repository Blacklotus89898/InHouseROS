# 0029. Log through `ihrs::core::log`, one line per message on stderr

- Status: Accepted
- Date: 2026-12-26

## Context

The libraries printed with `std::cout`, `std::cerr` and `printf`, each in its own format
(`[TCPReceiver] Client connected`, `[FSM] Entering: X`). Nothing said how serious a line was
or when it happened, and a program embedding the libraries could not quiet them. Unattended
runs (a scenario runner, then RL) need lines that can be filtered and read afterwards. The
design is in [docs/design/logging.md](../design/logging.md).

## Decision

A small log in `ihrs::core`: `log::debug`, `info`, `warn` and `error` take printf-style
arguments, checked by the compiler, and write `[name] HH:MM:SS.mmm level message` to stderr
in one `write(2)` call. `IHRS_LOG` sets the level (default `info`), `IHRS_NODE` the name
(default: the program's name). `ihrs launch` sets `IHRS_NODE` to each program's name in the
file and does not prefix such a line again. `set_sink` sends records elsewhere instead.

## Alternatives considered

- A `/log` shared-memory topic with an `ihrs log` tool, as well as stderr: deferred, about
  twice the work, until the scenario runner needs it. A sink is where it will plug in.
- `std::format` or streams: `std::format` needs GCC 13, and the floor is GCC 11; printf-style
  is checked by the compiler and matches how the demos already print.
- An existing library (spdlog, glog): a new mandatory dependency, ruled out.

## Consequences

Library lines are uniform and can be quieted. Programs still print their own output (usage,
the demo's decision panel) as before. `ihrs::algo` now links `ihrs::core`; the strict warnings
that `ihrs::core` passes on are skipped for targets that set `IHRS_RELAXED_WARNINGS`. Wall-clock
time, not simulated time: the libraries do not know about `/clock`.

Before 1.0 the level values were renamed `Debug`, `Info`, `Warn`, `Error`, `Off`, like every other
enum ([design](../design/v1-api.md)); `IHRS_LOG` still takes the lowercase words.
