// Prints strings read from a shared-memory segment.
// Usage: shm_subscriber [segment]  (default /my_shm)
#include <iostream>
#include <string>

#include <ihrs/ipc/shm_subscriber.hpp>

int main(int argc, char** argv) {
    const std::string segment = argc > 1 ? argv[1] : "/my_shm";
    ihrs::ipc::SharedMemorySubscriber sub(segment, 1024, [](const std::string& msg) {
        std::cout << "received: " << msg << std::endl;
    });
    sub.run(); // blocks until Ctrl+C
}
