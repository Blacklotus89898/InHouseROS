// Writes readings received over a WebRTC data channel to a shared-memory ring.
// Read them with struct_subscriber. Runs until killed.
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

// Helper: parse "id:1,value:0.5" into Reading
bool parse_msg(const std::string& str, Reading& msg) {
    std::istringstream ss(str);
    std::string token;
    while (std::getline(ss, token, ',')) {
        auto pos = token.find(':');
        if (pos == std::string::npos) continue;
        std::string key = token.substr(0, pos);
        std::string val = token.substr(pos + 1);

        try {
            if (key == "id") msg.id = std::stoi(val);
            else if (key == "value") msg.value = std::stof(val);
        } catch (...) {
            return false;
        }
    }
    return true;
}

int main() {
    try {
        ihrs::ipc::ShmRingPublisher<Reading> pub(kReadingSegment, 16, "/reading");
        WebRTCCallee callee(9000);
        std::thread rtc_thread([&callee] { callee.run(); });

        for (;;) {
            std::string raw;
            if (!callee.try_get_received_data(raw)) {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                continue;
            }
            Reading msg;
            if (parse_msg(raw, msg)) {
                pub.publish(msg);
                std::cout << "published: id=" << msg.id << ", value=" << msg.value << std::endl;
            } else {
                std::cerr << "cannot parse: " << raw << std::endl;
            }
        }
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        return 1;
    }
}
