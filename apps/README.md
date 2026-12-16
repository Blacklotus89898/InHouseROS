# Applications

Each executable is named after its source file and built to `build/<preset>/bin`.

## Tools

| Program | What it does |
| :--- | :--- |
| `bridge` | Forwards topics between shared memory and UDP, set up from the command line (`bridge --help`) |

## Demos

| Program | Shows |
| :--- | :--- |
| `odometry_node` | A node publishing its pose to a subscriber in the same process |
| `shm_publisher`, `shm_subscriber` | Strings over shared memory; both take an optional segment name |
| `shm_demo` | Two string publishers and two subscribers on one segment |
| `generic_shm_pub`, `generic_shm_sub` | A typed struct over shared memory |
| `generic_shm_pubsub` | The same, in one process |
| `dual_shm_pubsub` | Two segments feeding each other |
| `udp_receiver`, `udp_sender` | Typed topic over UDP; type lines in the sender |
| `tcp_receiver`, `tcp_sender` | Shared memory relayed over TCP |
| `zmq_demo_*`, `mqtt_demo_*`, `webrtc_*` | [Optional transports](../docs/guides/optional-transports.md) |

The TCP relay uses four terminals, started in this order:

```bash
shm_publisher            # writes /my_shm
tcp_receiver             # TCP 9001 -> /my_shm2
tcp_sender               # /my_shm -> TCP 9001
shm_subscriber /my_shm2  # prints what came through
```

The algorithm demos are in [`libs/algo/examples`](../libs/algo/README.md#examples).
