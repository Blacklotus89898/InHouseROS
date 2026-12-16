# Benchmarks

How long a message takes from one process to another, and how many get through per
second. Measured on 2026-12-16 with [`bench/ihrs_bench.cpp`](../bench/ihrs_bench.cpp)
and its counterparts for [iceoryx2](../bench/iceoryx2/src/main.rs) and
[ROS 2](../bench/ros2/ros2_bench.cpp).

## Summary

- The ring buffer replaces about 1 ms of polling delay with about 40 µs at 1 kHz, and
  delivers every sample at 1 and 10 kHz.
- For small messages it is faster than iceoryx2 on this machine. At 32 KiB iceoryx2 is
  faster when spinning or sending at full speed.
- ROS 2 takes almost 3 times as long as the bare ring at 1 kHz, and 4 to 9 times at
  10 kHz. That compares unequal work: ROS 2 is measured through its nodes and executor.
- InHouseROS topics are slower than ROS 2 today. The in-process topic alone waits
  0.3 to 0.6 ms for the 1 kHz executor, more than a whole ROS 2 trip between processes.
- The ring does much less than iceoryx2 or ROS 2: one publisher, no discovery, no type
  check beyond the size. These numbers do not make it a replacement.

## Latency

One way, median / 99th percentile, in microseconds. Lower is better.

At 1 kHz:

| Transport | 64 B | 4 KiB | 32 KiB |
|---|--:|--:|--:|
| In-process topic | 565 / 1,199 | 255 / 1,226 | 437 / 1,220 |
| SHM latest value | 1,056 / 1,367 | 1,058 / 1,367 | 1,186 / 1,379 |
| **SHM ring** | 41 / 90 | 41 / 58 | 45 / 74 |
| iceoryx2 | 48 / 87 | 48 / 124 | 55 / 179 |
| UDP loopback | 49 / 151 | 51 / 108 | 56 / 121 |
| ROS 2, Cyclone DDS | 110 / 166 | 112 / 158 | 127 / 199 |
| ROS 2, Fast DDS | 112 / 206 | 106 / 162 | 127 / 227 |
| **SHM ring**, spinning | 0.22 / 0.38 | 0.90 / 1.55 | 5.31 / 10 |
| iceoryx2, spinning | 1.18 / 1.96 | 1.75 / 2.53 | 4.34 / 5.84 |

At 10 kHz:

| Transport | 64 B | 4 KiB | 32 KiB |
|---|--:|--:|--:|
| In-process topic | 538 / 1,077 | 534 / 1,069 | 540 / 1,075 |
| SHM latest value | 69 / 153 | 77 / 154 | 82 / 158 |
| **SHM ring** | 2.00 / 39 | 2.56 / 40 | 7.12 / 45 |
| iceoryx2 | 4.08 / 39 | 4.54 / 43 | 6.74 / 47 |
| UDP loopback | 4.54 / 43 | 5.35 / 41 | 9.15 / 45 |
| ROS 2, Cyclone DDS | 16 / 58 | 17 / 70 | 32 / 93 |
| ROS 2, Fast DDS | 18 / 76 | 18 / 86 | 26 / 73 |
| **SHM ring**, spinning | 0.19 / 0.35 | 0.75 / 1.07 | 5.08 / 7.72 |
| iceoryx2, spinning | 0.51 / 0.79 | 0.99 / 1.47 | 3.06 / 6.18 |

"Spinning" receivers poll without sleeping and keep one CPU core busy. The others
sleep until data arrives, except the latest-value segment and the in-process topic,
which poll at the message rate and at 1 kHz.

## Throughput

The sender publishes without pause. Messages received per second, and the share lost:

| Transport | 64 B | 4 KiB | 32 KiB |
|---|--:|--:|--:|
| **SHM ring** | 4.08 M (1.4%) | 2.61 M (1.2%) | 0.37 M (0.5%) |
| iceoryx2 | 1.14 M (0.1%) | 1.02 M (0.1%) | 0.44 M (0.0%) |
| UDP loopback | 0.49 M (0.0%) | 0.38 M (0.1%) | 0.21 M (0.1%) |
| ROS 2, Cyclone DDS | 0.25 M (0.4%) | 0.12 M (32.0%) | 0.06 M (0.2%) |
| ROS 2, Fast DDS | 0.03 M (84.0%) | 0.03 M (84.5%) | 0.03 M (64.4%) |
| **SHM ring**, spinning | 4.58 M (2.5%) | 2.62 M (1.2%) | 0.38 M (0.1%) |
| iceoryx2, spinning | 2.99 M (0.0%) | 2.21 M (0.0%) | 0.60 M (0.0%) |

The queues overwrite old samples instead of slowing the sender, so some loss is expected
here. The ROS 2 rows are rough: Cyclone DDS lost between nothing and half of the messages
from one run to the next.

## Reading the numbers

- **At 1 kHz, sleeping receivers mostly measure the CPU waking up.** The ring, iceoryx2
  and UDP are close together there; at 10 kHz the CPU sleeps less deeply and the
  transports differ more.
- **The latest-value segment** waits for the next poll, and its publisher sleeps a full
  period after each write, so it runs below the requested rate.
- **The in-process topic** waits for the next 1 kHz executor tick: half a period on
  average.
- **Large messages favour iceoryx2.** The ring copies in 8-byte atomic steps, which the
  compiler cannot turn into a fast block copy.

## Method

- Publisher and subscriber are separate processes, except for the in-process topic.
  Each message carries its send time from the monotonic clock, which all processes share.
- Both queues hold 256 samples. Both receivers copy the sample out, so iceoryx2's
  zero-copy reads are not used; it would do better on large messages with them.
- The blocking iceoryx2 case sends an event after each sample, which is how iceoryx2
  wakes a sleeping receiver.
- ROS 2 uses a `SingleThreadedExecutor`, reliable delivery, a history of 256 and the
  middlewares' default settings, with discovery limited to this machine.
- Each case runs for 2 s, five times, alternating the programs. Tables show the median
  of the five runs. ROS 2 ran about ten minutes after the others; `ihrs_bench`, repeated
  before and after it, gave the same ring medians to within 15%. The first 100 samples of a run are not counted.

Machine: Intel i5-8365U laptop (4 cores, 8 threads), `powersave` governor, Linux 7.3.6,
GCC 16.2.1 (release preset), Rust 1.85.1, iceoryx2 0.9.3, ROS 2 Jazzy
from RoboStack (rclcpp 28.1.23, GCC 15.3). Nothing was pinned to a core
and the desktop was running, so the 99th percentiles vary between runs by up to several
times; the medians are much steadier. Not measured: ARM, several subscribers,
ROS 2 with loaned messages or tuned settings.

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
