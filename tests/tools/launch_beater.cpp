// For the tests of `ihrs launch`: publishes and beats on a ring every 50 ms. Once the file
// argv[2] exists, it keeps running but stops beating. With "stubborn" it ignores SIGINT and
// SIGTERM, so only SIGKILL stops it.
// Usage: launch_beater <segment> <stop file> [stubborn]
#include <ihrs/ipc/shm_ring.hpp>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <filesystem>
#include <string>
#include <thread>

namespace {
std::atomic<bool> g_stop{false};
}

int main(int argc, char** argv) {
    if (argc < 3) {
        std::fprintf(stderr, "usage: launch_beater <segment> <stop file> [stubborn]\n");
        return 2;
    }
    const bool stubborn = argc > 3 && std::string(argv[3]) == "stubborn";
    if (stubborn) {
        std::signal(SIGINT, SIG_IGN);
        std::signal(SIGTERM, SIG_IGN);
    } else {
        std::signal(SIGINT, [](int) { g_stop = true; });
        std::signal(SIGTERM, [](int) { g_stop = true; });
    }
    ihrs::ipc::ShmRingPublisher<int> pub(argv[1], 4, argv[1]);
    std::printf("beating\n");
    std::fflush(stdout);
    for (int i = 0; !g_stop; ++i) {
        if (!std::filesystem::exists(argv[2])) {
            pub.publish(i);
            pub.beat();
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
}
