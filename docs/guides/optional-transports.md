# Optional transports

TCP and UDP are always built. These need an extra dependency. Demo binaries are in
`build/<preset>/bin`.

| Transport | Option (default) | Dependency | Status |
| :--- | :--- | :--- | :--- |
| ZeroMQ | `IHRS_WITH_ZMQ` (on) | cppzmq, libzmq | Demo only |
| MQTT | `IHRS_WITH_MQTT` (off) | Eclipse Paho C++ | Demo only |
| WebRTC | `IHRS_WITH_WEBRTC` (off) | libdatachannel | Library target `ihrs::transport_webrtc` and demos |

ZeroMQ is skipped quietly when missing; MQTT and WebRTC print a warning, because
you asked for them.

## ZeroMQ

```bash
sudo apt-get install cppzmq-dev
cmake --preset debug && cmake --build --preset debug -j
./build/debug/bin/zmq_demo_subscriber   # terminal 1
./build/debug/bin/zmq_demo_publisher    # terminal 2
```

## MQTT

Install [Paho C++](https://github.com/eclipse-paho/paho.mqtt.cpp) and start a
broker. The compose file runs Mosquitto on port 1883:

```bash
docker compose -f apps/demos/transport/mosquitto.compose.yml up -d
cmake --preset debug -DIHRS_WITH_MQTT=ON && cmake --build --preset debug -j
./build/debug/bin/mqtt_demo_subscriber  # terminal 1
./build/debug/bin/mqtt_demo_publisher   # terminal 2
```

## WebRTC

Install libdatachannel:

```bash
git clone --recurse-submodules https://github.com/paullouisageneau/libdatachannel.git
cd libdatachannel
cmake -B build -DNO_TESTS=ON -DNO_EXAMPLES=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build -j && sudo cmake --install build
```

Then, from this repository:

```bash
cmake --preset debug -DIHRS_WITH_WEBRTC=ON && cmake --build --preset debug -j
./build/debug/bin/webrtc_demo_callee    # terminal 1, waits for the caller
./build/debug/bin/webrtc_demo_caller    # terminal 2, type lines to send
```

The peers exchange connection details over TCP port 9000 and use a public STUN
server. `webrtc_pub` writes what it receives to a shared-memory ring, where
`struct_subscriber` can read it; `webrtc_sub` sends what `struct_publisher` writes.
