# 0031. Keep the messaging libraries, the tool and the formats stable from 1.0

- Status: Accepted
- Date: 2026-12-27

## Context

Before 1.0 any release could break the API, and the installed package accepted only the same
minor version. Programs built on InHouseROS, such as the demo robot, need to know what an
update can break. The review before 1.0 ([design](../design/v1-api.md)) made the changes that
would otherwise need 2.0.

## Decision

From 1.0, InHouseROS follows semantic versioning for:

- the public headers of `ihrs::core`, `ihrs::ipc`, `ihrs::transport` and `ihrs::bridge`
  (`include/ihrs/<lib>/`, without `detail/` headers or `detail` namespaces);
- the `ihrs` tool (`topic`, `bag`, `launch`) and its options, and the launch file format;
- the formats between programs: the ring header (version 2), the UDP packet header, TCP
  framing and bags (`IHRSBAG1`).

A minor version adds; only a major version removes or changes. A format changes only together
with its own version number, and readers refuse versions they do not know, as they do now.
Patch versions fix bugs. The package (`find_package(InHouseROS 1.0)`) accepts any later 1.x.

Not covered, free to change in a minor version: `ihrs::algo`, the WebRTC classes
(`ihrs::transport_webrtc`, not built in CI), the demos and benchmarks, and log line text.

## Alternatives considered

- **Cover `ihrs::algo` too:** its mixed names, relaxed warnings and untested classes would
  hold 1.0 back for many PRs.
- **Cover the headers only:** programs could break on a 1.x update through the tool, launch
  files or formats, which they depend on as much as on the headers.

## Consequences

Breaking changes to the covered parts wait for 2.0; deprecate first, remove in the next
major. `ihrs::algo` can be brought under the promise later, in a minor version, once its
names, warnings and tests are in order.
