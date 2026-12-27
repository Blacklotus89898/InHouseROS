#include <ihrs/bridge/shm_ring_bridge.hpp>
#include <ihrs/bridge/udp_bridge.hpp>
#include <ihrs/core/context.hpp>
#include <ihrs/ipc/ring_info.hpp>
#include <ihrs/version.hpp>
#include <ihrs/algo/perception/occupancy_grid.hpp>

#include <iostream>

// Uses core, ipc, the bridge and algo the way another project would.
int main() {
    ihrs::core::Context ctx;
    const auto node = ctx.create_node("consumer");
    const ihrs::bridge::ShmRingTopicSink<int> sink(node, "/n", "/ihrs_test_install");
    node.create_publisher<int>("/n")->publish(42);

    const auto ring = ihrs::ipc::inspect_ring("/ihrs_test_install");
    // ihrs::algo, with the Eigen it was built with.
    ihrs::algo::perception::OccupancyGrid grid(10, 10, 0.1);
    grid.update(ihrs::algo::Pose2D(0.05, 0.05, 0), {ihrs::algo::Vector2(0.55, 0.05)});

    static_assert(IHRS_VERSION_MAJOR >= 0 && IHRS_VERSION_MINOR >= 0 && IHRS_VERSION_PATCH >= 0);
    std::cout << "InHouseROS " << IHRS_VERSION_STRING << "\n";
    const bool ok = ring && ring->topic == "/n" && ring->published == 1 &&
                    grid.isOccupied(0.55, 0.05) && !grid.isOccupied(0.25, 0.05);
    std::cout << (ok ? "ok" : "ring not as expected") << "\n";
    return ok ? 0 : 1;
}
