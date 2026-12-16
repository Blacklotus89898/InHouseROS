# 0009. Keep dependencies optional and compile them out when missing

- Status: Accepted
- Date: 2026-09-14 (recorded 2026-12-16)

## Context

Avoiding a heavy dependency stack is a goal of the project, yet ZeroMQ, MQTT,
WebRTC and SDL2 are each useful to someone.

## Decision

The middleware needs only C++20, pthreads and POSIX. Everything else is found by
CMake, guarded by an `IHRS_WITH_*` option where it adds a transport, and skipped
when absent. Eigen (header-only, a submodule) is needed by `ihrs::algo` alone. An
optional transport gets its own target, such as `ihrs::transport_webrtc`, so
linking `ihrs::transport` never pulls it in. CI builds a `minimal` preset.

## Alternatives considered

- **Vendor every dependency.** Reproducible, but slow to build and to maintain.
- **Package manager (Conan, vcpkg).** Good for products; an extra tool to learn
  for a small codebase.

## Consequences

- A fresh clone builds with a compiler, CMake and the Eigen submodule. Tests also
  download GoogleTest.
- CI does not build the ZeroMQ, MQTT or WebRTC code, so it can break unnoticed.
