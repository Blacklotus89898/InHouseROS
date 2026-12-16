// Publishes a counter as text to a shared-memory ring.
// Usage: shm_publisher [segment]   (default /my_shm)
#include "../demo_common.hpp"

#include <ihrs/ipc/shm_ring.hpp>

#include <chrono>
#include <iostream>
#include <string>
#include <thread>

int main(int argc, char** argv) {
    catch_ctrl_c();
    const std::string segment = argc > 1 ? argv[1] : "/my_shm";
    ihrs::ipc::ShmRingPublisher<Text64> pub(segment, 16, "/text");
    for (int count = 0; !g_interrupted; ++count) {
        const Text64 msg = Text64::of("count: " + std::to_string(count));
        pub.publish(msg);
        std::cout << "sent: " << msg.text << std::endl;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}
