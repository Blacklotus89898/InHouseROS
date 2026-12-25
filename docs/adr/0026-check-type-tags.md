# 0026. Check a type tag when a reader connects

- Status: Accepted
- Date: 2026-12-24

## Context

A ring reader checked only the element size, and a UDP source only the datagram size. Two
types of the same size read each other's bytes without an error, and so did a program built
with an older layout of the same type. The ring header already stored the type's name, but
only for `ihrs topic list`.

## Decision

A type's tag is its name as written in the source (`robot::Wheel`), plus `@<version>` when the
type declares `static constexpr std::uint32_t kTypeVersion` above 0 (`robot::Wheel@2`):
`ihrs::ipc::type_tag<T>()`.

- **Rings:** `ShmRingPublisher<T>` stores the tag in the header's type field and sets a new
  `typed` word in bytes of the first cache line that were unused, so the layout and the ring
  version stay. `ShmRingSubscriber<T>` refuses a typed ring with another tag, naming both.
  Rings that tools write (`ihrs topic pub`, `ihrs bag` replay) and rings from older builds are
  untyped: their type field is for people, and readers check the size as before.
- **UDP:** each datagram starts with a 16-byte header (magic `IHRS`, 4 reserved bytes, the
  64-bit FNV-1a hash of the tag), then the payload. `UdpTopicSource<T>` drops and counts
  anything else (`rejected()`) and reports the first on stderr.

## Alternatives considered

- A version field in the ring header, and ring version 3: a new header layout, and `ihrs bag`
  files would need it recorded too. In the tag string, the version travels with the name
  everywhere the name already goes.
- Refusing untyped rings: `ihrs topic pub` could no longer feed a typed program, which the
  demo's tests rely on.
- The whole tag in each datagram: up to 128 bytes per packet instead of 8.

## Consequences

- A renamed type with the same layout is refused; a changed layout with the same name and
  version is not. Checking the fields themselves needs message schemas (roadmap).
- UDP senders and receivers from before this change cannot talk to newer ones.
- A type that moves to another namespace changes its tag: both sides must be rebuilt.
- The name is the compiler's spelling: GCC and Clang may spell some template types
  differently, so two programs built with different compilers can refuse each other on such
  a type. Plain structs read the same.
