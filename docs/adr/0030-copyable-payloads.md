# 0030. Let in-process topics carry any copyable type, and drop `Codec<T>`

- Status: Accepted
- Date: 2026-12-27

## Context

[ADR 0006](0006-trivially-copyable-or-codec.md) required payloads to be trivially copyable or
to have a `Codec<T>`. No connection between programs ever used a codec: shared-memory rings
and the UDP bridge accept trivially copyable types only, and in-process topics copy the value
without encoding it. The codec was a gate that kept types like `std::string` off in-process
topics and did nothing else. The 1.0 review ([design](../design/v1-api.md)) is the last time to
remove it without a major version.

## Decision

`Pub<T>` and `Sub<T>` require `std::copy_constructible<T>`. `Codec<T>`, `has_codec` and
`is_wire_compatible_v` are removed. Rings and the UDP bridge keep their `static_assert` that
`T` is trivially copyable; a type that travels between programs is still a plain struct.

## Alternatives considered

- **Keep the codec and use it in the UDP bridge:** a second way to describe a message, before
  message schemas (on the roadmap) give one for every language.
- **Keep the old gate:** it rejects types in-process topics handle fine.

## Consequences

In-process topics can carry strings, vectors and other value types. A codec, if one comes
back, comes with message schemas and versioned formats, not as a C++ specialization.
