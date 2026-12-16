// Publishes a counter string to a shared-memory segment.
// Usage: shm_publisher [segment]   (default /my_shm)
#include <string>

#include <ihrs/ipc/shm_publisher.hpp>

int main(int argc, char** argv) {
    const std::string segment = argc > 1 ? argv[1] : "/my_shm";
    ihrs::ipc::SharedMemoryPublisher pub(
        segment, 1024, [](int count) { return "count: " + std::to_string(count); });
    pub.run(); // blocks until Ctrl+C
}
