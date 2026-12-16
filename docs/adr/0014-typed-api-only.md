# 0014. Keep one typed API and remove the string and untyped ones

- Status: Accepted
- Date: 2026-12-16

## Context

There were two ways to publish inside a process and three between processes. The oldest
of each came from the first version of the project:

- `core::Publisher` and `core::Subscriber` carried any `Message`, and the callback had to
  cast it to the right type. A wrong cast was undefined behaviour.
- `ipc::SharedMemoryPublisher` and `SharedMemorySubscriber` carried text of up to 1 KB,
  polled at a fixed rate, and replaced the program's `SIGINT` and `SIGTERM` handlers.

Only demos and tests still used them.

## Decision

Remove both pairs before v1.0. Inside a process, use `NodeHandle::create_publisher<T>()`
and `create_subscriber<T>()`. Between processes, use `ShmRingPublisher<T>` and
`ShmRingSubscriber<T>`, or the bridge. Text goes in a struct with a `char` array.

`Broker` stays public and still moves `Message` pointers: the typed endpoints are built on it.

## Alternatives considered

- **Mark them deprecated first:** useful when others depend on the code. Nobody does yet,
  and v1.0 would have to carry them.
- **Rebuild the string classes on top of the ring:** a second API for what a small
  struct already does.

## Consequences

- Payload types are checked: by the compiler for one endpoint, and when an endpoint is
  created for the topic as a whole.
- The library no longer touches signal handlers. A program that wants its segments
  removed on Ctrl+C handles the signal itself; `apps/demos/text_demo.hpp` shows how. A
  segment left behind is replaced when the publisher starts again.
- Code that used the old classes has to change.
