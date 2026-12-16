// Sends the readings of struct_publisher over a WebRTC data channel.
// Start struct_publisher first. Ends when it stops.
#include "../demo_common.hpp"

#include <ihrs/ipc/shm_ring.hpp>
#include <ihrs/transport/webrtc_callee.hpp>

#include <chrono>
#include <exception>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>

using namespace ihrs::transport;

// Serialize Reading to a string (e.g., "id:1,value:0.5")
std::string serialize_msg(const Reading& msg) {
    std::ostringstream oss;
    oss << "id:" << msg.id << ",value:" << msg.value;
    return oss.str();
}

int main() {
    using ihrs::ipc::Recv;
    try {
        ihrs::ipc::ShmRingSubscriber<Reading> sub(kReadingSegment);
        WebRTCCallee callee(9000);
        std::thread rtc_thread([&callee] { callee.run(); });

        Reading msg;
        for (Recv r = Recv::Empty; r != Recv::Disconnected;) {
            r = sub.receive(msg, std::chrono::seconds(1));
            if (r == Recv::Got || r == Recv::Overwritten) {
                callee.send_data(serialize_msg(msg));
            }
        }
        rtc_thread.join();
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        return 1;
    }
}
