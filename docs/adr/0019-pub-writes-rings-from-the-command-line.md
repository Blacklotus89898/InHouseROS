# 0019. Let `ihrs topic pub` write rings without a C++ type

- Status: Accepted
- Date: 2026-12-18

## Context

To drive a robot by hand, or to test one program alone, you had to write and build a
publisher in C++. `ihrs topic` could only read. The ring writer took its element type as a
template parameter, so a tool could not write samples whose layout it learns at run time.

## Decision

The ring writer works on bytes, with the element size fixed at compile time
(`RingWriter<T>`, as before) or read at run time (`RawRingPublisher`, for tools), as the
reader already did. `ihrs topic pub <topic> <values...> --as fields` turns the values
into one sample with the same field description `echo` uses, and publishes it at a fixed
rate until Ctrl+C or `--count`.

A ring has one publisher, so `pub` refuses a topic whose publisher is alive. It takes over
one whose publisher died, keeping its segment, size and depth, so the subscribers that
waited on it get the new samples. A ring that `pub` creates records the field description
as its type name; a later `pub` on it then needs no `--as`.

## Alternatives considered

- **Several publishers per ring:** writers would have to agree on slots, which needs a
  lock or a compare-and-swap loop shared between processes, against the crash-safety rule.
- **A command topic that every program reads next to its normal input:** each program
  would need code for it, and the demo can do the same with a small mux node.
- **Sending once and exiting:** the segment goes away with its publisher, and programs
  such as the demo simulator stop after a short silence, so `pub` repeats the sample.

## Consequences

- Any ring can be fed from a shell, so a program can run without its usual peers.
- To override a running publisher, stop it first, or publish on another topic and pick
  between the two in a node.
- `RawRingPublisher` is public API in `ring_info.hpp`, next to `RawRingSubscriber`.
- The typed writer compiles to the same loop as before: the element size stays a constant.
