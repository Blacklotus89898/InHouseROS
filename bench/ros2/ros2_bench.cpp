// ROS 2 counterpart of bench/ihrs_bench.cpp: same messages, pacing, queue size
// and statistics, printed in the same CSV format (no header).
//
// The middleware is the one named by RMW_IMPLEMENTATION.
#include "measure.hpp"

#include <ihrs_ros2_bench/msg/bench32768.hpp>
#include <ihrs_ros2_bench/msg/bench4096.hpp>
#include <ihrs_ros2_bench/msg/bench64.hpp>
#include <rclcpp/rclcpp.hpp>

#include <array>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>

namespace {

using namespace std::chrono_literals;
using namespace ihrs::bench;
using namespace ihrs_ros2_bench::msg;

rclcpp::QoS qos() { return rclcpp::QoS(rclcpp::KeepLast(256)).reliable(); }

template <typename M>
Result subscribe() {
    Recorder rec;
    auto node = std::make_shared<rclcpp::Node>("bench_sub");
    auto sub = node->create_subscription<M>(
        "/ihrs_bench", qos(), [&](const M& m) { rec.add(m.seq, m.sent_ns); });
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(node);
    std::thread spinner([&] { exec.spin(); });
    const auto give_up = clock_type::now() + 60s;
    while (!rec.finished() && clock_type::now() < give_up) {
        std::this_thread::sleep_for(10ms);
    }
    exec.cancel();
    spinner.join();
    return rec.result();
}

template <typename M>
std::uint64_t publish(int rate, std::chrono::milliseconds duration) {
    auto node = std::make_shared<rclcpp::Node>("bench_pub");
    auto pub = node->create_publisher<M>("/ihrs_bench", qos());
    const auto give_up = clock_type::now() + 20s;
    while (pub->get_subscription_count() == 0) {
        if (clock_type::now() > give_up) {
            throw std::runtime_error("no subscriber found");
        }
        std::this_thread::sleep_for(10ms);
    }
    std::this_thread::sleep_for(300ms); // let the subscriber find us too
    const auto sent = publish_for<M>(rate, duration, [&](const M& m) { pub->publish(m); });
    std::this_thread::sleep_for(1s); // deliver what is still queued
    return sent;
}

/// Runs `work` in a new process and returns the pipe its result arrives on.
/// DDS starts threads, so this process must never initialize rclcpp itself.
template <typename Work>
int start(Work work) {
    std::array<int, 2> fds{};
    if (::pipe(fds.data()) != 0) {
        throw std::runtime_error("pipe failed");
    }
    const pid_t child = ::fork();
    if (child < 0) {
        throw std::runtime_error("fork failed");
    }
    if (child == 0) {
        int status = 1;
        try {
            rclcpp::init(0, nullptr);
            const auto r = work();
            status = ::write(fds[1], &r, sizeof(r)) == static_cast<ssize_t>(sizeof(r)) ? 0 : 1;
            rclcpp::shutdown();
        } catch (const std::exception& e) {
            std::cerr << "ros2_bench: " << e.what() << '\n';
        }
        ::_exit(status);
    }
    ::close(fds[1]);
    return fds[0];
}

template <typename R>
R finish(int fd) {
    R r{};
    const bool ok = ::read(fd, &r, sizeof(r)) == static_cast<ssize_t>(sizeof(r));
    ::close(fd);
    ::wait(nullptr);
    if (!ok) {
        throw std::runtime_error("a benchmark process failed");
    }
    return r;
}

template <typename M>
void run_size(const std::string& label, std::size_t size, std::chrono::milliseconds duration) {
    static_assert(std::is_trivially_copyable_v<Result>);
    for (const int rate : {1000, 10000, 0}) {
        const int sub = start([] { return subscribe<M>(); });
        const int pub = start([&] { return publish<M>(rate, duration); });
        const auto sent = finish<std::uint64_t>(pub);
        const auto result = finish<Result>(sub);
        print_row(label, size, rate, sent, duration, result);
    }
}

} // namespace

int main(int argc, char** argv) {
    try {
        const std::chrono::milliseconds duration(argc > 1 ? std::stoi(argv[1]) : 3000);
        const char* rmw = std::getenv("RMW_IMPLEMENTATION");
        const std::string label = rmw != nullptr ? rmw : "ros2-default";
        run_size<Bench64>(label, 64, duration);
        run_size<Bench4096>(label, 4096, duration);
        run_size<Bench32768>(label, 32768, duration);
    } catch (const std::exception& e) {
        std::cerr << "ros2_bench: " << e.what() << "\nUsage: ros2_bench [milliseconds per case]\n";
        return 1;
    }
}
