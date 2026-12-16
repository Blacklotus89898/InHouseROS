# Applications

Each executable is named after its source file and built to `build/<preset>/bin`.

## Tools

| Program | What it does |
| :--- | :--- |
| `bridge` | Forwards topics between shared memory and UDP, set up from the command line (`bridge --help`) |
| `ihrs` | Looks at the topics of other processes, see below |

### `ihrs topic`

Works on any topic published through a shared-memory ring (`ShmRingTopicSink`,
`ShmRingPublisher` or `bridge --shm-ring-out`) by the same user on the same machine.

```console
$ ihrs topic list
TOPIC  TYPE  BYTES  DEPTH  SENT  PUBLISHER  SEGMENT
/imu   Imu   32     2      194   alive      /imu_ring

$ ihrs topic hz /imu --for 1
194.0 Hz

$ ihrs topic echo /imu --count 2 --as f64x3,i32
0.1 0 9.81 388
0.1 0 9.81 389
```

The tool does not know the publisher's types. `--as` describes the fields in order;
without it, `echo` prints hex.

## Demos

| Program | Shows |
| :--- | :--- |
| `odometry_node` | A node publishing its pose to a subscriber in the same process |
| `shm_publisher`, `shm_subscriber` | Text over a shared-memory ring; both take an optional segment name |
| `generic_shm_pub`, `generic_shm_sub` | The latest value of a struct over shared memory |
| `generic_shm_pubsub` | The same, in one process |
| `dual_shm_pubsub` | Two segments feeding each other |
| `udp_receiver`, `udp_sender` | Typed topic over UDP; type lines in the sender |
| `tcp_receiver`, `tcp_sender` | Shared memory relayed over TCP |
| `zmq_demo_*`, `mqtt_demo_*`, `webrtc_*` | [Optional transports](../docs/guides/optional-transports.md) |

The TCP relay uses four terminals, started in this order.
Stopping the publisher ends the sender and the receiver too:

```bash
shm_publisher            # writes /my_shm
tcp_receiver             # TCP 9001 -> /my_shm2
tcp_sender               # /my_shm -> TCP 9001
shm_subscriber /my_shm2  # prints what came through
```

The algorithm demos are in [`libs/algo/examples`](../libs/algo/README.md#examples).
