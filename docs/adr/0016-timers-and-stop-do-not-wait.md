# 0016. Run timers on their own schedule, and let signal handlers call `stop()`

- Status: Accepted
- Date: 2026-12-16

## Context

Found while building a robot on v0.3.0:

- Timers were checked once per cycle of `spin(hz)`. A 100 ms timer in a 1 Hz program fired
  once per second. [ADR 0011](0011-wake-the-executor-on-publish.md) had freed messages from
  the cycle, but not timers.
- `stop()` locked the broker's mutex. Called from a Ctrl+C handler, it could deadlock, so
  programs had to set a flag and check it in a timer, which made stopping slow as well.

## Decision

- The executor sleeps until the next message, timer or cycle, whichever comes first. The rate
  given to `spin()` only applies to `Node::on_update()`.
- `stop()` takes no lock: it sets a flag, changes the futex word the executor sleeps on and
  wakes it. These steps are allowed in a signal handler. The executor reads that word
  *before* it checks the flag, so a `stop()` in between is never missed.
- A timer period that is not positive throws, because it would keep a CPU core busy.

## Alternatives considered

- **A function that installs the handlers for you:** convenient, but
  [ADR 0014](0014-typed-api-only.md) took signal handlers out of the library on purpose. With
  a safe `stop()`, a program needs three lines.
- **`signalfd`:** needs every thread of the program to block the signal first.

## Consequences

- A timer shorter than the cycle now fires at its own rate. Programs that relied on the
  cycle to slow it down will see it fire more often.
- Adding a timer wakes the executor once.
