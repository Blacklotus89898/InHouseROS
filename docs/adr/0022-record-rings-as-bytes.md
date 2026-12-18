# 0022. Record topics as ring bytes in a file of our own

- Status: Accepted
- Date: 2026-12-18

## Context

To debug a robot, or show a run again, one wants to record its topics and publish them
later as they were: what `ros2 bag` does. The tool cannot know the types of the topics,
but rings carry their element size, depth, topic and type names
([ADR 0013](0013-find-topics-through-ring-headers.md)), and `RawRingSubscriber` and
`RawRingPublisher` read and write samples as bytes.

## Decision

`ihrs bag record` reads every wanted ring as bytes, one thread per ring, and appends each
sample with its arrival time to one file. `ihrs bag play` writes the samples back to the
same segments, with the same depth, topic and type, at the recorded times (scaled by
`--rate`). The file is ours: a magic string, then records of kind, length and contents:
a topic description, or a sample with its topic id and time. It is append-only, so a
recorder that is killed leaves a file that plays up to its last whole record.

Record joins a ring at its latest sample and looks for new rings every 200 ms, so it gets
topics published rarely (a map) and topics that start, or restart, later. Play refuses a
topic with a live publisher instead of fighting it for the ring.

## Alternatives considered

- **MCAP or rosbag2's SQLite format:** readable by other tools (Foxglove), but MCAP needs a
  library or a careful writer and wants a schema per channel, which we do not have; SQLite
  is a new dependency. A converter can come later if wanted.
- **One file per topic:** simpler to write, but playing back needs a merge by time.
- **Record inside the library (a node that subscribes):** needs the types at compile time.

## Consequences

- Recordings hold raw bytes in the machine's byte order and struct layout: they play back
  only to programs built with the same message structs, on a machine of the same kind.
- Times are when the recorder read the sample, not when it was published: a sample may be
  late by the recorder's wake-up time (micro-seconds), and play keeps the arrival order.
- A ring that overwrites faster than the recorder reads loses samples; record reports how
  many per topic.
- Topics inside one process, which have no ring, are not recorded.
