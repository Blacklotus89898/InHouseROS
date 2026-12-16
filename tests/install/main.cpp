#include <ihrs/bridge/shm_ring_bridge.hpp>
#include <ihrs/bridge/udp_bridge.hpp>
#include <ihrs/core/context.hpp>
#include <ihrs/ipc/ring_info.hpp>

#include <iostream>

// Uses core, ipc and the bridge the way another project would.
int main() {
    ihrs::core::Context ctx;
    const auto node = ctx.create_node("consumer");
    const ihrs::bridge::ShmRingTopicSink<int> sink(node, "/n", "/ihrs_test_install");
    node.create_publisher<int>("/n")->publish(42);

    const auto ring = ihrs::ipc::inspect_ring("/ihrs_test_install");
    const bool ok = ring && ring->topic == "/n" && ring->published == 1;
    std::cout << (ok ? "ok" : "ring not as expected") << "\n";
    return ok ? 0 : 1;
}
