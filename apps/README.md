# Applications

Each executable is named after its source file and built to `build/<preset>/bin`.

## Tools

| Program | What it does |
| :--- | :--- |
| `bridge` | Forwards topics between shared memory and UDP, set up from the command line (`bridge --help`) |
| `ihrs` | Looks at the topics of other processes, publishes on them, records and plays them back, and launches a robot's programs from a file, see below |

### `ihrs launch`

Starts the programs a launch file lists, restarts those that crash or stall, and stops them
all on Ctrl+C. The file format and the rules are in [docs/design/launch.md](../docs/design/launch.md).

```ini
[set]
map = sensors              # ihrs launch rover.launch map=truth
[defaults]
path = build               # where the programs are, relative to the file
[sim3d]
run = sim3d
watch = /odom 2s           # restarted if /odom's publisher stops beating for 2 s
required = true            # given up on: stop everything
[terrain_map]
run = terrain_map --source ${map}
after = /odom              # started once /odom has a live publisher
```

```console
$ ihrs launch rover.launch map=truth
launch: sim3d started (pid 4100)
launch: terrain_map started (pid 4107)
launch: sim3d stalled: /odom silent for 2.1s
launch: sim3d killed by signal 15
launch: sim3d restarting in 0.5s
launch: sim3d started (pid 4123)
```

A program that fails or stalls is restarted after 0.5 s, then 1, 2, 4 and 8 s. After more
than `tries` restarts (5) within 60 s, it is given up on.

Each line a program prints is shown after `[name] `, its section in the file. Programs that
log through `ihrs::core::log` get `IHRS_NODE=<name>`, so their lines carry the same prefix
once: `[astar] 04:12:03.452 warn  no path`. Set `IHRS_LOG=debug` (or `warn`, `error`, `off`)
in the environment of `ihrs launch` to choose what they log.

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

PUBLISHER is `alive`, `dead`, or `stalled 3.2s`: alive, but its executor has not run for over
a second (programs that publish through `ShmRingTopicSink` beat every 100 ms).

`top` shows every topic at once and updates in place until Ctrl+C. Here with the
[demo robot](https://github.com/Blacklotus89898/ihrs-demo-robot):

```console
$ ihrs topic top --as /odom=f64x6 --as /cmd_vel=f64x2 --as /imu=f64x3 --as /goal=f64x2,i32x2
TOPIC     TYPE   HZ     SENT  PUBLISHER  LATEST
/cmd_vel  Twist  50.0   189   alive      0.79987 0.053517
/goal     Goal   1.0    2     alive      2 2 1 0
/imu      Imu    200.0  766   alive      3.83 0.049177 0.16339
/odom     Odom   200.0  766   alive      3.83 2.0288 0.54088 1.5733 0.79821 0.13214
```

It rounds numbers to 5 digits; `echo` prints them exactly. A topic named with `--as` that
does not exist is shown as `missing`. When its output is not a terminal, `top` prints a
table every second.

The tool does not know the publisher's types. `--as` describes the fields in order;
without it, `echo` and `top` print hex.

`pub` sends one sample again and again, 10 times per second by default, until Ctrl+C or
`--count`. Here it drives the demo robot after its controller was stopped:

```console
$ ihrs topic pub /cmd_vel 0.5 -0.2 --as f64x2
```

A ring has one publisher: `pub` refuses a topic whose publisher is alive, and takes over
one whose publisher died, keeping its segment. A new topic gets the segment named after it,
or `--segment`. With `--segment`, only that segment counts, so a second robot with its own
segments can be driven while the first runs. Values follow `--as` in order and may be negative.

### `ihrs bag`

Records topics into a file, and publishes them again later with the same timing:

```console
$ ihrs bag record run.bag --for 30          # every topic; or name some: /odom /scan
$ ihrs bag info run.bag
run.bag: 8.1 s

TOPIC          TYPE      BYTES  SAMPLES  HZ     SEGMENT
/cmd_vel       Twist     16     402      49.7   /robot_cmd_vel
/map           Map       6440   17       2.1    /robot_map
/odom          Odom      48     1602     198.0  /robot_odom
...
$ ihrs bag play run.bag --rate 2 --loop     # twice as fast, again and again
$ ihrs bag play run.bag --topic /odom       # only some topics
```

`record` also picks up topics that start, or start again, while it runs, and takes the
latest sample of each topic when it joins, so that a map published rarely is not missed.
`play` writes the rings the samples came from, so the subscribers that were listening read
them as if the robot ran; it refuses topics whose publisher is alive.

## Demos

| Program | Shows |
| :--- | :--- |
| `odometry_node` | A node publishing its pose to a subscriber in the same process |
| `shm_publisher`, `shm_subscriber` | Text over a shared-memory ring; both take an optional segment name |
| `struct_publisher`, `struct_subscriber` | A struct over a shared-memory ring |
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
