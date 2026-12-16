// Prints the structs written by struct_publisher, until it stops.
#include "../demo_common.hpp"

#include <ihrs/ipc/shm_ring.hpp>

#include <chrono>
#include <exception>
#include <iostream>

int main() {
    using ihrs::ipc::Recv;
    try {
        ihrs::ipc::ShmRingSubscriber<Reading> sub(kReadingSegment);
        Reading msg;
        for (Recv r = Recv::Empty; r != Recv::Disconnected;) {
            r = sub.receive(msg, std::chrono::seconds(1));
            if (r == Recv::Got || r == Recv::Overwritten) {
                std::cout << "received: id=" << msg.id << ", value=" << msg.value << std::endl;
            }
        }
        std::cout << "publisher stopped\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << "\n";
        return 1;
    }
}
