# 0013. Find topics by reading the headers of shared-memory rings

- Status: Accepted
- Date: 2026-12-16

## Context

Nothing showed which topics other processes publish. To look at one, you had to write a
subscriber with the right segment name and the right C++ type.

## Decision

Each ring describes itself. Its header (now version 2) holds the topic name and the type
name as the compiler spells it, next to the element size and depth it already had. A
tool finds topics by opening every file in `/dev/shm` read-only and keeping those that
start with the ring's magic number. The `flock()` on the segment shows whether the
publisher is alive.

The magic number is now written last and replaces the `initialized` flag, so a tool
never sees a ring that is half built.

The names are only for people and tools. Subscribers still compare the element size and
nothing else: compilers spell type names differently, and the same struct may be declared
in two namespaces. `ihrs topic echo` prints hex, or decodes fields the user describes
with `--as`.

## Alternatives considered

- **A registry process or a shared registry segment:** one more thing that can crash,
  go stale or need locking. `/dev/shm` is already an up-to-date list.
- **Announcing topics over UDP multicast, as ROS 2 does:** needed to find topics on
  other machines, but rings never leave the machine.
- **Field names and types in the header:** `echo` would decode samples by itself, but
  C++20 has no reflection, so every payload type would have to describe itself by hand.

## Consequences

- `list`, `top`, `echo` and `hz` work on any ring without any setup in the publisher.
- Programs built before and after this change cannot share a ring; attaching throws.
- The tool sees only topics that go through a ring, and only those of the same user.
- A ring takes 256 more bytes. Latency did not change in the benchmark.
