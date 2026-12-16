// Prints text read from a shared-memory ring, until the publisher stops.
// Usage: shm_subscriber [segment]  (default /my_shm)
#include "../demo_common.hpp"

#include <ihrs/ipc/shm_ring.hpp>

#include <chrono>
#include <exception>
#include <iostream>
#include <string>

int main(int argc, char** argv) {
    using ihrs::ipc::Recv;
    const std::string segment = argc > 1 ? argv[1] : "/my_shm";
    try {
        ihrs::ipc::ShmRingSubscriber<Text64> sub(segment);
        Text64 msg;
        for (Recv r = Recv::Empty; r != Recv::Disconnected;) {
            r = sub.receive(msg, std::chrono::seconds(1));
            if (r == Recv::Got || r == Recv::Overwritten) {
                std::cout << "received: " << msg.text << std::endl;
            }
        }
        std::cout << "publisher stopped\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << "\n";
        return 1;
    }
}
