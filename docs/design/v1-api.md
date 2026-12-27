# v1.0: the public API to keep stable

Status: approved 2026-12-27, not built.

## Why

The roadmap's next item is v1.0 "once the public API is stable". After 1.0, a breaking change
needs 2.0, so what we would change anyway is changed now, and what 1.0 keeps is written down.

## Scope (chosen: A)

Covered by the 1.0 promise: `ihrs::core`, `ihrs::ipc`, `ihrs::transport` (without WebRTC),
`ihrs::bridge`, the `ihrs` command line (`topic`, `bag`, `launch`), the launch file format,
and the formats between programs: the ring header (version 2), the UDP packet header, TCP
framing and bags (`IHRSBAG1`).

Experimental, free to change in 1.x: `ihrs::algo`, the WebRTC classes, anything in a
`detail` namespace or `detail/` header.

Rejected: B (everything, algo too: its names, warnings and untested classes would hold 1.0
back for many PRs); C (headers only: the demo and other programs could break on a 1.x update
through the CLI, launch files or formats).

## Changes before 1.0

Breaking:

1. Transport classes `UDPSender`, `UDPReceiver`, `TCPSender`, `TCPReceiver` become
   `UdpSender`, `UdpReceiver`, `TcpSender`, `TcpReceiver` (as `UdpTopicSink`). No aliases:
   nobody outside the demo uses them, and 1.0 would have to keep the aliases.
2. Receiver callbacks take `std::span<const std::byte>` (valid for the call only), as the
   senders do, in place of `const std::string&`.
3. `Codec<T>`, `has_codec` and `is_wire_compatible_v` go. No connection between programs can
   use a codec (rings and the UDP bridge need trivially copyable types), and in-process topics
   copy the value. `Pub<T>`/`Sub<T>` need `std::copy_constructible<T>`; ADR 0006 is superseded.
4. `log::Level` values become `Debug`, `Info`, `Warn`, `Error`, `Off`. `IHRS_LOG` text stays
   lowercase.
5. `Broker::instance()` goes; `Context::global().broker()` is the one way.

Not breaking:

6. `ipc::Start` and `ipc::NoPublisherError` move into public headers (`ipc/start.hpp`,
   `ipc/errors.hpp`), included where they were.
7. `ihrs/version.hpp` (installed with core): `IHRS_VERSION_MAJOR`, `_MINOR`, `_PATCH`,
   `IHRS_VERSION_STRING`, generated from the project version.
8. The package config's compatibility becomes `SameMajorVersion`.
9. ADR 0031 writes the promise: what is covered, what is experimental, semantic versioning
   (breaking only in a major version; formats change only with their own version number, and
   readers refuse others, as now).

## Left to the builder

Where each doc line changes, test names, the exact wording of the ADRs. Release v1.0.0 and the
demo move are separate, each with the owner's OK.
