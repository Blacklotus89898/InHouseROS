//! iceoryx2 counterpart of bench/ihrs_bench.cpp: same messages, pacing,
//! queue size and statistics, printed in the same CSV format (no header).
//!
//! `iox2` blocks on an iceoryx2 event that the publisher sends after each
//! sample; `iox2-spin` polls without sleeping.

use iceoryx2::prelude::*;
use std::error::Error;
use std::io::{BufRead, BufReader};
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

const WARMUP: u64 = 100;
const IDLE_NS: u64 = 500_000_000;
const QUEUE: usize = 256;

fn now_ns() -> u64 {
    let mut ts = libc::timespec { tv_sec: 0, tv_nsec: 0 };
    unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts) };
    ts.tv_sec as u64 * 1_000_000_000 + ts.tv_nsec as u64
}

fn subscribe(name: &str, size: usize, spin: bool) -> Result<(), Box<dyn Error>> {
    let node = NodeBuilder::new().create::<ipc::Service>()?;
    let service = node
        .service_builder(&name.try_into()?)
        .publish_subscribe::<[u64]>()
        .subscriber_max_buffer_size(QUEUE)
        .enable_safe_overflow(true)
        .open_or_create()?;
    let subscriber = service.subscriber_builder().buffer_size(QUEUE).create()?;
    let event = node.service_builder(&name.try_into()?).event().open_or_create()?;
    let listener = event.listener_builder().create()?;
    println!("ready");

    let mut latencies: Vec<f64> = Vec::with_capacity(1 << 20);
    let mut copy = vec![0u64; size / 8];
    let (mut received, mut last, mut last_new) = (0u64, 0u64, 0u64);
    while last_new == 0 || now_ns() - last_new <= IDLE_NS {
        if !spin {
            listener.timed_wait_all(|_| {}, Duration::from_millis(100))?;
        }
        while let Some(sample) = subscriber.receive()? {
            // Copy out, as the InHouseROS subscriber does.
            copy.copy_from_slice(sample.payload());
            let now = now_ns();
            let (seq, sent) = (std::hint::black_box(&copy)[0], copy[1]);
            if seq > last {
                last = seq;
                received += 1;
                last_new = now;
                if seq > WARMUP {
                    latencies.push((now - sent) as f64 / 1000.0);
                }
            }
        }
    }
    latencies.sort_by(|a, b| a.total_cmp(b));
    let at = |q: f64| match latencies.len() {
        0 => 0.0,
        n => latencies[(q * (n - 1) as f64) as usize],
    };
    println!("{received} {} {} {} {}", at(0.5), at(0.99), at(0.999), at(1.0));
    Ok(())
}

fn run_case(size: usize, rate: u64, spin: bool, duration: Duration) -> Result<(), Box<dyn Error>> {
    let name = format!("ihrs_bench_{}", std::process::id());
    let node = NodeBuilder::new().create::<ipc::Service>()?;
    let service = node
        .service_builder(&name.as_str().try_into()?)
        .publish_subscribe::<[u64]>()
        .subscriber_max_buffer_size(QUEUE)
        .enable_safe_overflow(true)
        .open_or_create()?;
    let publisher = service.publisher_builder().initial_max_slice_len(size / 8).create()?;
    let event = node.service_builder(&name.as_str().try_into()?).event().open_or_create()?;
    let notifier = event.notifier_builder().create()?;

    let mut child = Command::new(std::env::current_exe()?)
        .args(["subscribe", &name, &size.to_string(), &spin.to_string()])
        .stdout(Stdio::piped())
        .spawn()?;
    let mut lines = BufReader::new(child.stdout.take().unwrap()).lines();
    lines.next().ok_or("subscriber died")??;

    let mut msg = vec![0u64; size / 8];
    let start = Instant::now();
    let mut next = start;
    while start.elapsed() < duration {
        if rate > 0 {
            next += Duration::from_nanos(1_000_000_000 / rate);
            std::thread::sleep(next.saturating_duration_since(Instant::now()));
        }
        msg[0] += 1;
        msg[1] = now_ns();
        publisher.loan_slice_uninit(msg.len())?.write_from_slice(&msg).send()?;
        if !spin {
            notifier.notify()?;
        }
    }
    let result = lines.next().ok_or("subscriber died")??;
    child.wait()?;

    let secs = duration.as_secs_f64();
    let fields: Vec<f64> = result.split(' ').map(str::parse).collect::<Result<_, _>>()?;
    let rate = if rate > 0 { rate.to_string() } else { "max".into() };
    println!(
        "{},{size},{rate},{:.0},{:.0},{:.3},{:.3},{:.3},{:.3}",
        if spin { "iox2-spin" } else { "iox2" },
        msg[0] as f64 / secs,
        fields[0] / secs,
        fields[1], fields[2], fields[3], fields[4]
    );
    Ok(())
}

fn main() -> Result<(), Box<dyn Error>> {
    set_log_level(LogLevel::Error);
    let args: Vec<String> = std::env::args().collect();
    if args.get(1).map(String::as_str) == Some("subscribe") {
        return subscribe(&args[2], args[3].parse()?, args[4].parse()?);
    }
    let ms = args.get(1).map_or(Ok(3000), |a| a.parse())?;
    for size in [64, 4096, 32768] {
        for rate in [1000, 10000, 0] {
            for spin in [false, true] {
                run_case(size, rate, spin, Duration::from_millis(ms))?;
            }
        }
    }
    Ok(())
}
