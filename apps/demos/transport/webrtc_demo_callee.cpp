// Waits for one webrtc_demo_caller, then echoes its messages while run() lasts.
#include <exception>
#include <iostream>

#include <ihrs/transport/webrtc_callee.hpp>

int main() {
    try {
        ihrs::transport::WebRTCCallee callee;
        callee.run();
        callee.send_data("goodbye from callee");
    } catch (const std::exception& e) {
        std::cerr << "[Callee] Exception: " << e.what() << std::endl;
        return 1;
    }
}
