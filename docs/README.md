# Documentation

| I want to… | Read |
| :--- | :--- |
| Understand how the system works today | [`architecture.md`](architecture.md) |
| Know why it works that way | [`adr/`](adr/README.md) |
| See what comes next | [`roadmap.md`](roadmap.md) |
| Understand one mechanism in depth | [`design/`](design/) |
| See measured latency and throughput | [`benchmarks.md`](benchmarks.md) |
| Set up ZeroMQ, MQTT or WebRTC | [`guides/optional-transports.md`](guides/optional-transports.md) |
| Use one library | [core](../libs/core/README.md) · [ipc](../libs/ipc/README.md) · [transport](../libs/transport/README.md) · [bridge](../libs/bridge/README.md) · [algo](../libs/algo/README.md) |
| Run a demo | [`apps/`](../apps/README.md) |
| See how the project got here | [`history/`](history/README.md) |

Each fact has one home: current behaviour in `architecture.md`, reasons in an ADR,
plans in `roadmap.md`. When a design is built, update its file to match the code and
summarize it in `architecture.md`; move designs that were replaced to `history/`.
