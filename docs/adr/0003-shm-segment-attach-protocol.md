# 0003. RAII `ShmSegment` with a bounded attach protocol

- Status: Accepted
- Date: 2026-12-14

## Context

Four SHM endpoint classes each reimplemented open/map/cleanup and shared the
same bugs:

- The name was a borrowed `const char*`; the bridge passed `string::c_str()`,
  so `shm_unlink()` at destruction could read freed memory.
- A reader attaching between the creator's `shm_open()` and `ftruncate()` mapped
  an empty file; the first access raised SIGBUS.
- Waiting for the `initialized` flag spun forever if the creator died first.
- `ftruncate()` was unchecked, sizes smaller than the layout were accepted, and
  the classes were copyable despite owning a mapping.

Regression tests are in `tests/ipc/test_shm.cpp` (`AttachToUninitialized…`,
`AttachBeforeCreatorSized…`, `RejectsSizeSmallerThanLayout`,
`PublisherOwnsNameAndUnlinks…`).

## Decision

`ihrs::ipc::detail::ShmSegment` owns name, fd, mapping and (for the creator)
the unlink. Attach protocol:

1. Creator: `shm_open(O_CREAT|O_EXCL)` → checked `ftruncate` → `mmap` → init the
   robust mutex → `initialized.store(true, release)`.
2. Attacher: `shm_open` → poll `fstat` until the size reaches the expected size →
   `mmap` → poll `initialized` (acquire). Both waits are bounded by a timeout
   (default 2 s) and throw `std::runtime_error` when it expires.

Segments are created with mode `0600`, and attaching to a segment whose owner
is not the effective user is refused: a name squatted by another local user
would otherwise make us lock a mutex in memory they control. A segment with any
group/other permission bit (e.g. a stale `0666` segment from an older build) is
also refused rather than `chmod`-ed: another user may already have it mapped.

`detail::GenericLayout<T>` is the single layout definition shared by the generic
publisher and subscriber, with a `static_assert` that `std::atomic<bool>` is
lock-free (required for a flag in shared memory).

## Alternatives considered

- **Creator builds the segment under a temporary name and `rename`s it.** POSIX
  shm has no atomic rename; it would need `memfd` plus fd passing over a socket.
- **Fail immediately instead of waiting.** Makes start-up order matter between
  processes; a short bounded wait is friendlier and still terminates.

## Consequences

- No SIGBUS or endless spin; every failure is an exception with a clear message.
- Endpoints are rule-of-zero for users and cannot be copied.
- Processes of different users can no longer share a segment. Cross-user
  setups would need an explicit, configurable group mode.
- Still no magic/version/type hash in the segment: both sides must agree on `T`.
  This is planned for SHM v2 (Stage 3).
