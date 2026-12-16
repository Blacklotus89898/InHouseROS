# 0007. Bind each topic to one payload type by hash

- Status: Accepted
- Date: 2026-09-14 (recorded 2026-12-16)

## Context

Topics are strings. Nothing stopped one node from publishing `Imu` on a topic
that another node read as `Odometry`.

## Decision

`type_hash<T>()` hashes the compiler's signature for `T` at compile time. The
first typed endpoint binds its hash to the topic; an endpoint with a different
hash throws `TypeMismatchError` from its constructor. The binding is
reference-counted and released with the last endpoint.

## Alternatives considered

- **`std::type_index`.** Works in-process, but gives no value that can be stored
  in a segment header or a packet later.
- **User-supplied type names.** Stable across compilers, but easy to get wrong.

## Consequences

- Type mistakes fail at start-up with a clear message.
- The hash is only valid within one binary: it depends on the compiler and is not
  sent over SHM or UDP. Cross-process checking needs a different identity.
- The untyped `Publisher`/`Subscriber` API bypasses the check; `Sub<T>` ignores
  untyped messages.
