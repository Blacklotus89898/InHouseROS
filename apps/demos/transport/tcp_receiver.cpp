// Publishes messages received over TCP to the shared-memory ring /my_shm2.
// Serves one sender, then exits.
#include "../demo_common.hpp"

#include <ihrs/ipc/shm_ring.hpp>
#include <ihrs/transport/tcp_receiver.hpp>

#include <cstring>
#include <iostream>
#include <string>

int main() {
    ihrs::ipc::ShmRingPublisher<Text64> pub("/my_shm2", 16, "/text_from_tcp");

    // TCP is a stream: a callback may bring part of a message, or several.
    std::string buffer;
    ihrs::transport::TcpReceiver receiver(9001, [&](std::span<const std::byte> bytes) {
        buffer.append(reinterpret_cast<const char*>(bytes.data()), bytes.size());
        while (buffer.size() >= sizeof(Text64)) {
            Text64 msg;
            std::memcpy(&msg, buffer.data(), sizeof(msg));
            msg.text[sizeof(msg.text) - 1] = '\0'; // do not trust the network
            buffer.erase(0, sizeof(msg));
            std::cout << "received: " << msg.text << std::endl;
            pub.publish(msg);
        }
    });
    receiver.run(); // until the sender disconnects
}
