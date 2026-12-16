# 0018. Let ring readers start with the latest sample

- Status: Accepted
- Date: 2026-12-16

## Context

A ring reader got only samples published after it attached. A topic that is published once,
such as a map or a goal, was lost for readers that started later, so publishers had to
repeat it ([ADR 0015](0015-one-shared-memory-transport.md)). A source that finds a restarted
publisher up to 50 ms late missed its first samples in the same way.

## Decision

The reader chooses: `Start::Next`, the default, or `Start::Latest`, which first delivers the
newest sample already in the ring. `ShmRingSubscriber` and `ShmRingTopicSource` accept it. A
source uses it again for every new publisher.

The ring keeps its samples anyway, so neither the publisher nor the memory layout changes.

## Alternatives considered

- **The publisher chooses, like "transient local" in ROS 2:** there, both sides must agree or
  they silently do not connect. Only the reader knows whether an old sample is useful.
- **`Latest` as the default:** an old velocity command must not move a robot that just started.
- **Deliver everything still in the ring:** no use for it yet. It can be added as another
  `Start` value.

## Consequences

- A goal or map can be published once.
- The sample can be old. Put a timestamp in it if that matters.
- The sample is gone once the publisher ends: a source ignores the ring of a dead one.
- Subscribers inside one process are not covered. Create them before the source.
