# Benchmarks

How long a message takes from one process to another, and how many get through per
second. Measured on 2026-12-16 with [`bench/ihrs_bench.cpp`](../bench/ihrs_bench.cpp)
and its counterparts for [iceoryx2](../bench/iceoryx2/src/main.rs) and
[ROS 2](../bench/ros2/ros2_bench.cpp).

## Summary

- **Between two nodes**, ROS 2 takes at least twice as long as InHouseROS at 1 kHz, and
  about 3 to 6 times as long at 10 kHz.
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
| Between two nodes | **InHouseROS topic over the ring** | 48 / 105 | 44 / 89 | 21 / 120 |
| Between two nodes | ROS 2, Cyclone DDS | 95 / 232 | 114 / 234 | 118 / 281 |
| Between two nodes | ROS 2, Fast DDS | 120 / 245 | 117 / 254 | 117 / 270 |
| Transport only | **SHM ring** | 41 / 72 | 41 / 103 | 45 / 85 |
| Transport only | iceoryx2 | 50 / 112 | 50 / 175 | 50 / 125 |
| Transport only | UDP loopback | 49 / 164 | 50 / 142 | 58 / 149 |
| Transport only | SHM latest value | 1,049 / 1,358 | 1,057 / 1,366 | 1,078 / 1,387 |
| Transport only | **SHM ring**, spinning | 0.24 / 0.81 | 0.94 / 6.49 | 5.17 / 24 |
| Transport only | iceoryx2, spinning | 1.25 / 11 | 1.75 / 13 | 4.41 / 24 |
| Inside one process | **InHouseROS topic** | 42 / 102 | 42 / 100 | 42 / 99 |

At 10 kHz:

| Measured | System | 64 B | 4 KiB | 32 KiB |
|---|---|--:|--:|--:|
| Between two nodes | **InHouseROS topic over the ring** | 2.83 / 44 | 3.79 / 40 | 10 / 53 |
| Between two nodes | ROS 2, Cyclone DDS | 16 / 88 | 17 / 78 | 32 / 100 |
| Between two nodes | ROS 2, Fast DDS | 18 / 68 | 19 / 81 | 26 / 98 |
| Transport only | **SHM ring** | 2.05 / 35 | 2.67 / 42 | 7.09 / 47 |
| Transport only | iceoryx2 | 4.25 / 47 | 4.72 / 46 | 6.83 / 48 |
| Transport only | UDP loopback | 4.60 / 44 | 5.59 / 47 | 9.27 / 53 |
| Transport only | SHM latest value | 77 / 153 | 82 / 155 | 82 / 159 |
| Transport only | **SHM ring**, spinning | 0.20 / 0.47 | 0.80 / 2.53 | 5.07 / 20 |
| Transport only | iceoryx2, spinning | 0.52 / 2.02 | 1.00 / 3.64 | 3.13 / 17 |
| Inside one process | **InHouseROS topic** | 2.52 / 39 | 2.56 / 40 | 3.32 / 40 |

"Spinning" receivers poll without sleeping and keep one CPU core busy. The others
sleep until data arrives, except the latest-value segment, which polls at the message
rate.

## Throughput

The sender publishes without pause. Messages received per second, and the share lost:

| Measured | System | 64 B | 4 KiB | 32 KiB |
|---|---|--:|--:|--:|
| Between two nodes | **InHouseROS topic over the ring** | 3.13 M (1%) | 1.77 M (1%) | 0.24 M (5%) |
| Between two nodes | ROS 2, Cyclone DDS | 0.24 M (1%) | 0.20 M (0%) | 0.06 M (0%) |
| Between two nodes | ROS 2, Fast DDS | 0.04 M (82%) | 0.03 M (84%) | 0.03 M (64%) |
| Transport only | **SHM ring** | 4.03 M (1%) | 2.56 M (1%) | 0.36 M (0%) |
| Transport only | iceoryx2 | 1.13 M (0%) | 0.99 M (0%) | 0.43 M (0%) |
| Transport only | UDP loopback | 0.48 M (0%) | 0.37 M (0%) | 0.21 M (0%) |
| Transport only | **SHM ring**, spinning | 4.53 M (2%) | 2.55 M (1%) | 0.36 M (0%) |
| Transport only | iceoryx2, spinning | 3.00 M (0%) | 2.17 M (0%) | 0.52 M (5%) |
| Inside one process | **InHouseROS topic** | 2.69 M (13%) | 1.76 M (1%) | 0.75 M (0%) |

No system here slows the sender down, so some loss is expected. The
Cyclone DDS results are rough: in earlier runs it lost up to half of the messages at 4 and
32 KiB.

## Reading the numbers

- **At 1 kHz, most of the time is Linux waking a sleeping thread**, roughly 40 µs each
  time. A message between two InHouseROS nodes wakes only the receiver's executor, which
  is why it takes hardly longer than the bare ring. At 10 kHz the CPU sleeps less deeply and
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
the 99th percentiles vary a lot between runs; the medians are steadier. At 1 kHz
a whole run sometimes finds the CPU awake and takes 15 to 20 µs instead of 45, so
differences of that size mean nothing there. Not measured: ARM, several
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
