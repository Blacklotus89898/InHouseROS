# 0028. Start a robot's programs from a launch file with `ihrs launch`

- Status: Accepted
- Date: 2026-12-26

## Context

The demos started their programs with shell scripts: `program &`, a `sleep` so that one
program's topics exist before the next starts, and a `trap` to stop them all. When a program
crashed or hung, nothing noticed, and a long run was lost. Since heartbeats
([0027](0027-heartbeats-in-ring-headers.md)), a hung program shows as stalled, but nothing
acted on it. Unattended runs (a scenario runner, then RL) need programs that come back by
themselves. The design is in [docs/design/launch.md](../design/launch.md).

## Decision

`ihrs launch <file> [name=value ...]` reads an INI-style file, one `[section]` per program
(`run`, `after`, `watch`, `restart`, `tries`, `required`, `optional`), plus `[set]` for
values that the command line can change, and `[defaults]`. It is parsed by hand.

- A program that fails, is killed, or stays stalled is restarted. The waits double from
  0.5 s to 8 s. After more than `tries` restarts within 60 s, the program is given up on;
  a `required` one stops everything, and the supervisor exits 1.
- A stall is found through a topic the file names (`watch = /odom 2s`), because a ring does
  not record which process created it. A watched topic is stalled when its publisher is
  alive and its beat is older than the limit. A publisher that died, or one that never
  beats (rings written by tools), is not a stall.
- Each program runs in its own process group. Signals go to the group, and Ctrl+C in the
  terminal reaches only the supervisor. When a program's main process ends, whatever it
  left in its group is killed: shells start background commands with SIGINT ignored, and a
  restart must not find the last run's children still there.
- Ctrl+C sends SIGINT to every program, then SIGKILL after 3 s.

## Alternatives considered

- **A C++ supervisor library, with one launcher program per robot.** More flexible, but
  every change needs a rebuild, and it does not suit someone working at a terminal.
- **systemd user units.** Restarts come for free, but there is no stall detection and no
  link to topics, it is awkward in tests and CI, and it is a lot to ask of every user.
- **YAML or TOML.** Familiar, but it needs a library, and the project takes no new
  mandatory dependencies.
- **The creator's pid in the ring header, to find stalled programs without `watch`.** It
  is automatic, but it changes the header and is wrong for rings of tools and for forked
  children. Kept for later if `watch` proves tedious.

## Consequences

A robot's start-up is one file, and the shell scripts become thin wrappers. Crashed and
hung programs come back, with a line saying why, and a crash loop ends in one give-up line.
The demo moves to launch files in its own PR. Launch files do not cover other machines, and
a running launch cannot be controlled from another terminal.
