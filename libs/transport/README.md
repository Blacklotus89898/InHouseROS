# ihrs::transport

Network transports behind one small interface. TCP and UDP are always built.
WebRTC is a separate optional target, `ihrs::transport_webrtc`; ZeroMQ and MQTT
exist only as demos. Setup: [optional transports](../../docs/guides/optional-transports.md).

```mermaid
flowchart TD
    APP["application"] --> I["PacketSender\n(interface)"]
    I --> TCP["TcpSender\nreliable, ordered byte stream"]
    I --> UDP["UdpSender\nconnectionless datagrams"]
    APP2["application"] --> R1["TcpReceiver\nrun()/stop()"]
    APP2 --> R2["UdpReceiver\nrun()/stop()"]
```

## Interface contract

`PacketSender` (outbound):

- `connect(ip, port)` prepares the transport; call before `send()`.
- `send(data)` returns `true` only if the **full** payload was handed to
  the socket; no partial sends escape the interface.
- `close()` is idempotent; the destructor closes.

Receivers (inbound):

- `run()` blocks — put it on a dedicated thread.
- `stop()` (from any other thread) unblocks `accept()`/`recv()`/`recvfrom()`
  via `shutdown()`, so `run()` returns promptly. This is what makes the
  receivers unit-testable.
- The callback gets the bytes as `std::span<const std::byte>`, valid only during the call;
  a UDP callback may get an empty one (an empty datagram).
- TCP delivers a **byte stream**: one `send()` may arrive as several
  callbacks and vice versa — frame your protocol above this layer. UDP
  preserves datagram boundaries but may drop or reorder.

## Example: shared memory to UDP

To forward a topic, use [`ihrs::bridge`](../bridge/README.md) instead.

```cpp
#include <ihrs/ipc/shm_ring.hpp>
#include <ihrs/transport/udp_sender.hpp>

int main() {
    ihrs::transport::UdpSender udp;
    udp.connect("192.168.1.20", 9870);

    ihrs::ipc::ShmRingSubscriber<Imu> sub("/imu");
    Imu sample;
    for (;;) {
        const auto r = sub.receive(sample, std::chrono::seconds(1));
        if (r == ihrs::ipc::Recv::Disconnected) {
            return 0; // the publisher is gone
        }
        if (r != ihrs::ipc::Recv::Empty) {
            udp.send(std::as_bytes(std::span(&sample, 1)));
        }
    }
}
```

## Transport selection guide

| Scope | Transport | Notes |
| :--- | :--- | :--- |
| Same machine, high rate | `ihrs::ipc` (shared memory) | Prefer over any socket |
| LAN control/state | UDP | Low latency, tolerate loss |
| Reliable commands | TCP | Frame the stream yourself |
| WAN / NAT traversal | WebRTC (optional) | Browser-compatible data channels |
| Fleet telemetry | MQTT (optional) | Broker-based, low frequency |

## Tests

`tests/transport/` — TCP and UDP loopback delivery plus prompt-stop
behavior. Run with `ctest --preset debug`.
