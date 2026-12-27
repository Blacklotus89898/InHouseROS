# 0006. Require payloads to be trivially copyable or to have a `Codec<T>`

- Status: Superseded by 0030
- Date: 2026-09-14 (recorded 2026-12-16)

## Context

A `shared_ptr` cannot cross a process boundary, and copying the bytes of a type
that holds pointers corrupts it silently. The typed API needs one rule for what
may be published.

## Decision

`Pub<T>` and `Sub<T>` check at compile time that `T` has a codec. Trivially
copyable types get one automatically (`memcpy`); other types must specialize
`Codec<T>` with `encoded_size`, `encode` and `decode`.

## Alternatives considered

- **Protobuf, CDR or FlatBuffers.** Solve versioning and cross-language use, but
  add a mandatory dependency and a code generator (see ADR 0009).
- **Trivially copyable types only.** Simpler, but rules out strings and vectors
  for good.

## Consequences

- An unsafe payload is a compile error, not corrupted data.
- The automatic codec is raw memory: both ends need the same struct layout and
  byte order.
- The SHM and UDP bridges still accept trivially copyable types only.
