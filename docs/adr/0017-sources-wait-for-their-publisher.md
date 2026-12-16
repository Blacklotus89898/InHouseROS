# 0017. Let ring sources start before their publisher

- Status: Accepted
- Date: 2026-12-16

## Context

`ShmRingTopicSource` followed a publisher that restarted, but threw if the publisher had
never started. Programs had to be started in the right order, and two programs that read
from each other could not start at all without a retry loop in each of them.

## Decision

A source without a publisher waits: it looks for one when it is created and then every
50 ms, as it already did after a restart. `connected()` tells whether there is one.

`ShmRingSubscriber` still throws, but now tells two cases apart:

- `NoPublisherError`: the segment does not exist, is not ready, or was left behind by a dead
  publisher and does not fit. Trying again later can work, so the source waits.
- any other `std::runtime_error`: there is a publisher, but its ring cannot be used, for
  example because its elements have another size. The source's constructor passes it on.

## Alternatives considered

- **Wait in the constructor:** blocks the program, and two programs that wait for each
  other never start.
- **Wait after every error:** hides mistakes such as two programs built with different
  structs.

## Consequences

- Programs can start in any order.
- A wrong segment name no longer fails at once. Check `connected()` or `ihrs topic list`.
- If a publisher with another element size starts *after* the source, nobody is there to
  catch an error: the source stays disconnected.
