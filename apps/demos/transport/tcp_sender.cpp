// Sends every message of the shared-memory ring /my_shm over TCP.
#include "../demo_common.hpp"

#include <ihrs/ipc/shm_ring.hpp>
#include <ihrs/transport/tcp_sender.hpp>

#include <chrono>
#include <exception>
#include <iostream>
#include <span>

int main() {
    using ihrs::ipc::Recv;
    try {
        ihrs::ipc::ShmRingSubscriber<Text64> sub("/my_shm");
        ihrs::transport::TCPSender tcp;
        if (!tcp.connect("127.0.0.1", 9001)) {
            std::cerr << "TCP connection failed\n";
            return 1;
        }
        Text64 msg;
        for (Recv r = Recv::Empty; r != Recv::Disconnected;) {
            r = sub.receive(msg, std::chrono::seconds(1));
            if (r != Recv::Got && r != Recv::Overwritten) {
                continue;
            }
            std::cout << "sending: " << msg.text << std::endl;
            if (!tcp.send(std::as_bytes(std::span(&msg, 1)))) {
                std::cerr << "TCP send failed\n";
                return 1;
            }
        }
    } catch (const std::exception& e) {
        std::cerr << e.what() << "\n";
        return 1;
    }
}
