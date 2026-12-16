// Sends stdin lines over a WebRTC data channel. Start webrtc_demo_callee first.
#include <exception>
#include <iostream>
#include <string>

#include <ihrs/transport/webrtc_caller.hpp>

int main() {
    try {
        ihrs::transport::WebRTCCaller caller("127.0.0.1", 9000);
        caller.start();

        std::cout << "Type messages to send ('exit' or Ctrl+D to quit):\n";
        std::string line;
        while (std::getline(std::cin, line) && line != "exit") {
            caller.send_data(line);
        }
        caller.close();
    } catch (const std::exception& e) {
        std::cerr << "[Caller] Exception: " << e.what() << std::endl;
        return 1;
    }
}
