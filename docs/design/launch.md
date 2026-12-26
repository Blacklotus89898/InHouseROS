# `ihrs launch`: start, watch and restart a robot's programs

Status: accepted ([ADR 0028](../adr/0028-launch-files.md)); roadmap "Toward industry use", item 4.

## Why

The demos start their programs with shell scripts: `program &` lines, a `sleep` so that one
program's topics exist before the next starts, and a `trap` that stops everything on Ctrl+C.
When a program crashes or hangs, nothing notices: the rover stops in the middle of the hills
and the run is lost. Since v0.13.0 a hung program is visible (`stalled` in `ihrs topic list`),
but nothing acts on it.

Long unattended runs come next on the roadmap (a scenario runner, then RL), and they need
programs that come back by themselves. Restarting comes first; a cleaner way to start and
set up everything by hand comes with it.

## Goals

- One file lists a robot's programs, their arguments, their order and their restart rules.
- A program that exits with an error, is killed by a signal, or stays stalled too long is
  restarted, with a growing wait between tries, and given up on after too many.
- Values in the file can be changed from the command line (`map=truth`), so one file covers
  what the demo's environment variables do today.
- Ctrl+C stops every program promptly, and the supervisor exits with a status that tests can
  check.

## Non-goals

- Starting programs on other machines; running containers; cgroups and limits.
- A daemon, or controlling a running launch from another terminal (`ihrs topic list` and
  `top` already show the topics).
- Logging levels and formats (roadmap item 5). Here each output line only gets the
  program's name in front of it.

## Anti-goals

- A new mandatory dependency or a format that needs one (no YAML or TOML library).
- A supervisor that can hang: every wait is bounded and Ctrl+C always ends it.
- Restarting forever in a loop that fills the terminal and hides the first error.

## Approaches

1. **`ihrs launch <file>` in the existing tool, with a small INI-style file parsed by hand.**
   Chosen. It works from the terminal, needs no rebuild to change, and keeps the
   no-dependency rule. The supervisor's logic lives in a header next to `bag.hpp`, so it is
   unit-tested without starting the tool.
2. **A C++ supervisor library, with one small launcher program per robot.** More flexible
   (rules written as code), but every change needs a rebuild, and it is not what someone at a
   terminal wants.
3. **systemd user units.** Restarts for free, but no stall detection, no relation to topics,
   awkward in tests and CI, and not something to ask of every user.

## The file

```ini
# run3d.launch: the rover on the hills.
[set]                     # values; `ihrs launch run3d.launch map=truth` overrides them
map = sensors
rocks = ${map}
view =                    # `view=--view` opens sim3d's window

[defaults]                # applies to every program below unless it says otherwise
restart = on-failure      # always | on-failure | never
tries = 5                 # restarts allowed within 60 s, then it is given up on
path = build              # where programs are looked up first, relative to the file

[sim3d]
run = sim3d ${view}       # looked up in `path` (default: the file's folder), then in PATH
watch = /odom 2s          # restart if /odom is stalled for 2 s
required = true           # given up on: stop everything, exit 1

[terrain_map]
run = terrain_map --source ${map}
after = /odom             # start once this topic has a live publisher (at most 10 s)

[planner_astar]
run = path_planner astar --3d
after = /odom

[viewer3d]
run = viewer3d --map ${map}
optional = true           # not built (no SDL2): skipped, with one line saying so
```

- A section is one program; its name prefixes the program's output (`[sim3d] ...`) and
  names it in the supervisor's messages. The program gets it as `IHRS_NODE`, so lines it
  logs through `ihrs::core::log` already start with `[sim3d] ` and are not prefixed again
  ([ADR 0029](../adr/0029-logging.md)).
- `run` is split on spaces; no shell, so no quoting rules beyond that. `${name}` takes a
  value from `[set]`, and a name not set is an error before anything starts.
- `run` is split on spaces after values are put in, and empty words are dropped, so an
  empty value works as a flag that is off.
- `after` waits for a topic's ring to exist with a live publisher. It replaces the
  scripts' `sleep`. If the topic is not ready within 10 s, the program starts anyway, and
  one line says so.
- A program whose executable is not found is an error before anything starts, unless it
  is `optional`.
- `watch` needs a topic because a ring does not record which process created it: the file
  says which topic shows that this program is alive. Without `watch`, only exits count.
- Unknown keys, sections without `run`, and bad values are errors that name the line.

## Behaviour

- Programs start in file order, each after its `after` topic is ready.
- **Exit 0:** restarted only with `restart = always`.
- **Error exit or signal:** restarted with `on-failure` and `always`.
- **Stalled past its limit:** SIGTERM, then SIGKILL 2 s later, then restarted like a
  failure. The program's ring stays behind and is replaced when the new process creates it,
  as today.
- **Waits between restarts:** 0.5 s, doubling up to 8 s. They reset after 60 s of running.
- **More than `tries` restarts within 60 s:** the program is given up on, and the
  supervisor says so once. If the program is `required`, everything stops and the
  supervisor exits 1.
- **When a program's main process ends:** whatever it left in its process group is killed.
  Shells start background commands with SIGINT ignored, and a restart must not find the
  last run's children still there.
- **Every program ended, none due a restart:** the supervisor exits, 0 if none failed,
  else 1.
- **Ctrl+C, SIGTERM or SIGHUP** (its terminal closed): SIGINT to every program, SIGKILL to any still running after 3 s.
  The supervisor exits 0, or 1 if a required program was given up on.
- **Output:** each line a program writes gets its name in front. Every start, exit, stall,
  restart and give-up is printed as one line, so the terminal shows what happened.

## Where it goes

- `apps/tools/launch.hpp` (parsing the file, restart decisions with time passed in, so tests
  need no clock) and `apps/tools/launch.cpp` (processes, signals, the loop), with the
  `launch` command added to `ihrs`.
- Tests in `tests/tools/`:
  - the parser, values and errors;
  - restart decisions and waits, with times given;
  - a real launch of small test programs that crash, hang or exit, checking that each is
    restarted, given up on and stopped as described.
- An ADR for the file format and the stall rule. `apps/README.md`, `docs/architecture.md`
  and the roadmap get updated.
- Then, in a separate demo PR, `run.sh` and `run3d.sh` become `.launch` files, and the two
  scripts call them, keeping the `MAP=`, `VIEW=` and `AUTO=` variables.

## Left to the builder

The names of internal types, how output lines are read (a poll loop over the programs'
pipes), and the exact wording of messages.
