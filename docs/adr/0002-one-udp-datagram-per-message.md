# 0002. One UDP datagram per message, no length prefix

- Status: Accepted; amended by [0026](0026-check-type-tags.md) (a type-tag header before the payload)
- Date: 2026-12-14

## Context

The UDP bridge wrapped every payload in the TCP length-prefix framing and fed
received datagrams through `FrameExtractor`. `UDPReceiver` read into a 1 KiB
buffer, so any payload over ~1 KiB was silently truncated; the extractor then
waited for bytes that would never arrive, and every later datagram was misparsed.
Any message type larger than 1 KiB was broken.

Regression tests: `UdpTransportTest.LargeDatagramArrivesIntact`,
`UdpBridgeTest.LargePayloadThroughUdpLoopback`.

## Decision

- UDP already preserves message boundaries: one datagram carries exactly one
  encoded payload, with no prefix. Framing stays for TCP only.
- `UDPReceiver` reads into a buffer of the maximum IPv4 UDP payload (65,507 bytes).
- `UdpTopicSource<T>` discards datagrams whose size is not `sizeof(T)`;
  `UdpTopicSink<T>` rejects at compile time a `T` that cannot fit in one datagram.

## Alternatives considered

- **Keep framing and enlarge the buffer.** Still pays 4 bytes and a copy per
  message, and one lost or truncated datagram still corrupts the stream state.
- **Fragmentation/reassembly for large payloads.** Real work (sequence numbers,
  timeouts); deferred until a use case needs messages over 64 KiB. SHM is the
  path for large local data.

## Consequences

- Wire-format change: old and new bridge binaries cannot talk to each other.
  Both ends live in this repo, so they upgrade together.
- No type or version tag on the wire yet: a same-sized foreign datagram is
  accepted. A header with a type hash is future work.
