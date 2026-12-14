# Architecture Decision Records

One short file per design decision (format: `0000-template.md`). An ADR is
never edited after acceptance except to mark it superseded; write a new one.

| ADR | Decision | Status |
| :-- | :--- | :--- |
| [0001](0001-cancel-queued-tasks-on-unsubscribe.md) | Cancel queued broker tasks on unsubscribe (liveness flag) | Accepted |
| [0002](0002-one-udp-datagram-per-message.md) | One UDP datagram per message, no length prefix | Accepted |
| [0003](0003-shm-segment-attach-protocol.md) | RAII `ShmSegment` with a bounded attach protocol | Accepted |

Earlier decisions are recorded in `docs/design_review.md` and the stage plans;
they will be converted to ADRs during the docs cleanup.
