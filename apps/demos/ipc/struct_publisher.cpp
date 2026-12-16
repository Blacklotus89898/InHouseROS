// Publishes a struct to a shared-memory ring ten times per second.
#include "../demo_common.hpp"

#include <ihrs/ipc/shm_ring.hpp>

#include <chrono>
#include <thread>

int main() {
    catch_ctrl_c();
    ihrs::ipc::ShmRingPublisher<Reading> pub(kReadingSegment, 16, "/reading");
    for (int i = 0; !g_interrupted; ++i) {
        pub.publish({i, static_cast<float>(i) * 0.5f});
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}
