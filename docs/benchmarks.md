# Benchmarks

How long a message takes from one process to another, and how many get through per
second. Measured on 2026-12-16 with [`bench/ihrs_bench.cpp`](../bench/ihrs_bench.cpp)
and its counterparts for [iceoryx2](../bench/iceoryx2/src/main.rs) and
[ROS 2](../bench/ros2/ros2_bench.cpp).

## Summary

- **Between two nodes**, InHouseROS and ROS 2 are level at 1 kHz. At 10 kHz InHouseROS
  takes a little over half as long.
- **The ring alone** is faster than iceoryx2 for small messages on this machine. At
  32 KiB iceoryx2 is faster when spinning or sending at full speed.
- At 1 and 10 kHz nothing was lost, except by the latest-value segment.
- InHouseROS does much less than ROS 2 or iceoryx2: one publisher per ring, no
  discovery, no reliable delivery, no type check beyond the size.

## Latency

One way, median / 99th percentile, in microseconds. Lower is better. Compare systems
only within the same kind of measurement:

- *Between two nodes*: from `publish()` in one process to the callback in another,
  through each system's executor.
- *Transport only*: the bare transport, without nodes or callbacks.
- *Inside one process*: from `publish()` to a callback on the executor thread.

At 1 kHz:

| Measured | System | 64 B | 4 KiB | 32 KiB |
|---|---|--:|--:|--:|
| Between two nodes | **InHouseROS topic over the ring** | 112 / 231 | 114 / 192 | 123 / 205 |
| Between two nodes | ROS 2, Cyclone DDS | 106 / 164 | 102 / 183 | 125 / 222 |
| Between two nodes | ROS 2, Fast DDS | 110 / 238 | 117 / 198 | 113 / 220 |
| Transport only | **SHM ring** | 42 / 91 | 36 / 74 | 48 / 137 |
| Transport only | iceoryx2 | 46 / 98 | 47 / 96 | 49 / 135 |
| Transport only | UDP loopback | 50 / 132 | 49 / 106 | 56 / 111 |
| Transport only | SHM latest value | 977 / 1,350 | 1,059 / 1,377 | 1,088 / 1,385 |
| Transport only | **SHM ring**, spinning | 0.23 / 0.53 | 0.92 / 2.86 | 5.27 / 18 |
| Transport only | iceoryx2, spinning | 1.25 / 4.24 | 1.76 / 4.31 | 4.40 / 18 |
| Inside one process | **InHouseROS topic** | 47 / 92 | 42 / 80 | 43 / 88 |

At 10 kHz:

| Measured | System | 64 B | 4 KiB | 32 KiB |
|---|---|--:|--:|--:|
| Between two nodes | **InHouseROS topic over the ring** | 8.84 / 57 | 9.97 / 74 | 17 / 81 |
| Between two nodes | ROS 2, Cyclone DDS | 15 / 79 | 17 / 64 | 31 / 96 |
| Between two nodes | ROS 2, Fast DDS | 18 / 62 | 19 / 87 | 26 / 94 |
| Transport only | **SHM ring** | 2.09 / 39 | 2.69 / 37 | 7.12 / 43 |
| Transport only | iceoryx2 | 4.19 / 42 | 4.60 / 43 | 6.80 / 41 |
| Transport only | UDP loopback | 4.58 / 44 | 5.53 / 43 | 9.22 / 49 |
| Transport only | SHM latest value | 83 / 154 | 79 / 155 | 81 / 159 |
| Transport only | **SHM ring**, spinning | 0.19 / 0.39 | 0.77 / 1.39 | 5.09 / 14 |
| Transport only | iceoryx2, spinning | 0.52 / 1.25 | 1.00 / 1.66 | 3.17 / 7.35 |
| Inside one process | **InHouseROS topic** | 2.75 / 42 | 2.79 / 42 | 3.34 / 41 |

"Spinning" receivers poll without sleeping and keep one CPU core busy. The others
sleep until data arrives, except the latest-value segment, which polls at the message
rate.

## Throughput

The sender publishes without pause. Messages received per second, and the share lost:

| Measured | System | 64 B | 4 KiB | 32 KiB |
|---|---|--:|--:|--:|
| Between two nodes | **InHouseROS topic over the ring** | 2.80 M (59%) | 0.95 M (46%) | 0.08 M (67%) |
| Between two nodes | ROS 2, Cyclone DDS | 0.24 M (0%) | 0.19 M (0%) | 0.05 M (19%) |
| Between two nodes | ROS 2, Fast DDS | 0.04 M (82%) | 0.04 M (84%) | 0.03 M (64%) |
| Transport only | **SHM ring** | 4.04 M (1%) | 2.63 M (1%) | 0.37 M (1%) |
| Transport only | iceoryx2 | 1.13 M (0%) | 1.00 M (0%) | 0.42 M (3%) |
| Transport only | UDP loopback | 0.48 M (0%) | 0.38 M (0%) | 0.21 M (0%) |
| Transport only | **SHM ring**, spinning | 4.54 M (2%) | 2.61 M (1%) | 0.37 M (0%) |
| Transport only | iceoryx2, spinning | 2.96 M (0%) | 2.18 M (0%) | 0.59 M (0%) |
| Inside one process | **InHouseROS topic** | 2.78 M (17%) | 1.90 M (1%) | 0.81 M (0%) |

No system here slows the sender down, so some loss is expected. An InHouseROS topic loses
about half of the messages at this rate: they pass through a queue of 1024 tasks that
drops the oldest. The ROS 2 results at 4 and 32 KiB are rough: Cyclone DDS lost between
nothing and almost half of them from one run to the next.

## Reading the numbers

- **At 1 kHz, most of the time is Linux waking a sleeping thread**, roughly 40 µs each
  time. A message between two InHouseROS nodes wakes three: the sender's executor, the
  bridge worker and the receiver's executor. At 10 kHz the CPU sleeps less deeply and
  each wake-up costs less.
- **The latest-value segment** waits for the next poll, and its publisher sleeps a full
  period after each write, so it runs below the requested rate.
- **Large messages favour iceoryx2.** The ring copies in 8-byte atomic steps, which the
  compiler cannot turn into a fast block copy.

## Method

- Publisher and subscriber are separate processes, except inside one process. Each
  message carries its send time from the monotonic clock, which all processes share.
- Queues hold 256 samples, except the broker's 1024 tasks. Both ring and iceoryx2
  receivers copy the sample out, so iceoryx2's zero-copy reads are not used; it would do
  better on large messages with them.
- The blocking iceoryx2 case sends an event after each sample, which is how iceoryx2
  wakes a sleeping receiver.
- ROS 2 uses a `SingleThreadedExecutor`, reliable delivery and the middlewares' default
  settings, with discovery limited to this machine.
- Each case runs for 2 s, five times, alternating the programs. Tables show the median
  of the five runs. The first 100 samples of a run are not counted.

Machine: Intel i5-8365U laptop (4 cores, 8 threads), `powersave` governor, Linux 7.3.6,
GCC 16.2.1 (release preset), Rust 1.85.1, iceoryx2 0.9.3, ROS 2 Jazzy from RoboStack
(rclcpp 28.1.23, GCC 15.3). Nothing was pinned to a core and the desktop was running, so
the 99th percentiles vary a lot between runs; the medians are steadier. At 1 kHz,
differences of 10 to 20 µs are within that variation. Not measured: ARM, several
subscribers, ROS 2 with loaned messages or tuned settings.

## Run it

```bash
cmake --preset release && cmake --build --preset release -j
./build/release/bin/ihrs_bench 2000        # milliseconds per case; prints CSV

(cd bench/iceoryx2 && cargo run --release -- 2000) # needs Rust 1.85+ and libclang

# in a ROS 2 Jazzy environment
cmake -S bench/ros2 -B build/ros2 && cmake --build build/ros2 -j
export LD_LIBRARY_PATH=$PWD/build/ros2:$LD_LIBRARY_PATH
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
RMW_IMPLEMENTATION=rmw_fastrtps_cpp ./build/ros2/ros2_bench 2000
```
