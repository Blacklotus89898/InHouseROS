# 0004. Let a `Context` own the broker, with a global default

- Status: Accepted
- Date: 2026-09-14 (recorded 2026-12-16)

## Context

`Broker::instance()` was a singleton. Tests shared state through it, and one
process could not host two isolated buses.

## Decision

`Context` owns a `Broker` and is the only class that can construct one.
`Context::global()` holds the process-wide default, and `Broker::instance()`
returns its broker, so existing code keeps working. Executors and typed
endpoints can be bound to any context.

## Alternatives considered

- **Keep the singleton.** Simplest, but tests cannot be isolated from each other.
- **Require an explicit context everywhere.** Cleaner, but it breaks every caller
  and makes the smallest example longer.

## Consequences

- Tests and embedded uses get real isolation.
- Two ways to reach a broker exist; new code should prefer a context.
- A context must outlive every endpoint created from it.

`Broker::instance()` was removed before 1.0 ([design](../design/v1-api.md)):
`Context::global().broker()` is the one way to the default broker.
