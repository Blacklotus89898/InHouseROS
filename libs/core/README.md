# ihrs::core

In-process publish/subscribe middleware: the "brainstem" of InHouseROS.
Typed topics, a thread-safe broker, and an executor that
delivers messages as they arrive and runs control loops at a fixed rate.

```mermaid
flowchart LR
    PUB["Pub&lt;T&gt;\nodom topic"] -->|enqueue| BROKER["Broker\nbounded queue"]
    BROKER -->|spin_once| EXEC["Executor\nwakes on messages"]
    EXEC -->|on_update dt, fixed rate| NODE["Node\nyour robot logic"]
    SUB["Sub&lt;T&gt;\nRAII token"] -->|register| BROKER
    BROKER -->|callbacks| SUB
```

## Components

| Class | Purpose |
| :--- | :--- |
| `Context` | Owns a broker; creates nodes |
| `NodeHandle` | Creates the endpoints below (`create_publisher<T>`, `create_subscriber<T>`) |
| `Broker` | Thread-safe topic registry + bounded pending queue (drop-oldest) |
| `Pub<T>` | Publishes values of `T` on a topic; never blocks |
| `Sub<T>` | RAII registration; destructor removes the callback safely |
| `Node` | `on_init()` / `on_update(dt)` contract for executor-driven logic |
| `Executor` | Dispatches messages on arrival, runs timers on time and nodes at a fixed rate; prompt `stop()` |

## Semantics

- **Delivery is asynchronous**: `publish()` only enqueues; callbacks run on
  the thread that calls `Broker::spin_once()` (usually the `Executor`
  thread). One spinning thread ⇒ callbacks never race each other.
- **Direct subscribers** (`create_direct_subscriber`) run inside `publish()` instead, on
  the publisher's thread. They suit short, thread-safe work such as handing a message to
  another transport.
- **Event sources** (`add_source`) let the executor sleep on something outside the
  process, such as a shared-memory ring, and serve it on its own thread.
- **Back-pressure**: the pending queue is bounded (default 1024). When full,
  the oldest task is dropped and `Broker::dropped_count()` increments.
  Inspect it in your telemetry if you care about message loss.
- **Lifetime**: a `Sub<T>` must not outlive its callback's captures; a
  `Node` must outlive the `Executor` it was added to.
- **Threading**: `Executor::stop()` may be called from any thread, a callback or a
  signal handler.

## Minimal example

```cpp
#include <ihrs/core/context.hpp>
#include <ihrs/core/executor.hpp>
#include <ihrs/core/typed.hpp>

struct Pose2D { double x, y, theta; };

int main() {
    using namespace ihrs::core;

    Context ctx;
    auto node = ctx.create_node("demo");
    auto sub = node.create_subscriber<Pose2D>("/odom", [](const Pose2D& p) { /* use p */ });
    auto pub = node.create_publisher<Pose2D>("/odom");
    pub->publish({1.0, 2.0, 0.5});

    Executor exec(ctx);
    exec.spin(100.0); // until stop()
}
```

To end on Ctrl+C, so that destructors run and remove shared-memory segments:

```cpp
static Executor* g_exec = &exec; // `exec` as above
std::signal(SIGINT, [](int) { g_exec->stop(); });
exec.spin(100.0);
std::signal(SIGINT, SIG_DFL); // before `exec` is destroyed
```

## Tests

`tests/core/` — broker delivery, RAII unsubscription, bounded queue,
executor rate and prompt-stop behavior. Run with `ctest --preset debug`.
