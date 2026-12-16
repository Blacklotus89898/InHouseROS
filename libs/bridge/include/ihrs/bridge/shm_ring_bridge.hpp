#pragma once

#include <ihrs/core/typed.hpp>
#include <ihrs/ipc/shm_ring.hpp>

#include <algorithm>
#include <atomic>
#include <bit>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

namespace ihrs::bridge {

/// Forwards every message of a typed topic into a shared-memory ring.
///
/// `qos.depth` sets how many samples the ring keeps, rounded up to a power of
/// two (at least 2). Writes happen on the executor thread and never wait for
/// readers. Destroy the sink while the executor is stopped.
template <typename T>
class ShmRingTopicSink final {
public:
    ShmRingTopicSink(core::NodeHandle node, const std::string& topic, const std::string& segment,
                     const core::QoS& qos = {})
        : ring_(segment, std::bit_ceil(std::max<std::size_t>(qos.depth, 2))),
          sub_(node.create_subscriber<T>(topic, [this](const T& v) { ring_.publish(v); }, qos)) {}

    ShmRingTopicSink(const ShmRingTopicSink&) = delete;
    ShmRingTopicSink& operator=(const ShmRingTopicSink&) = delete;

private:
    ipc::ShmRingPublisher<T> ring_;
    std::shared_ptr<core::Sub<T>> sub_; // last: unsubscribes before the ring goes
};

/// Publishes every sample of a shared-memory ring on a typed topic.
///
/// The segment must exist at construction (std::runtime_error otherwise). If
/// its publisher goes away later, the source waits for a new one.
template <typename T>
class ShmRingTopicSource final {
public:
    ShmRingTopicSource(core::NodeHandle node, const std::string& topic, std::string segment)
        : segment_(std::move(segment)),
          pub_(node.create_publisher<T>(topic)),
          ring_(std::make_unique<ipc::ShmRingSubscriber<T>>(segment_)),
          worker_([this] { run(); }) {}

    ~ShmRingTopicSource() {
        running_.store(false, std::memory_order_relaxed);
        worker_.join();
    }

    ShmRingTopicSource(const ShmRingTopicSource&) = delete;
    ShmRingTopicSource& operator=(const ShmRingTopicSource&) = delete;

    /// Samples lost because this source was too slow.
    [[nodiscard]] std::uint64_t dropped() const noexcept {
        return dropped_.load(std::memory_order_relaxed);
    }

private:
    static constexpr std::chrono::milliseconds kPoll{20}; // bounds shutdown time

    void run() {
        T sample{};
        std::uint64_t dropped_before = 0; // by rings of earlier publishers
        while (running_.load(std::memory_order_relaxed)) {
            if (ring_ == nullptr) {
                try {
                    ring_ = std::make_unique<ipc::ShmRingSubscriber<T>>(segment_, kPoll);
                } catch (const std::runtime_error&) {
                    std::this_thread::sleep_for(kPoll); // no publisher yet
                    continue;
                }
            }
            switch (ring_->receive(sample, kPoll)) {
            case ipc::Recv::Got:
                pub_->publish(sample);
                break;
            case ipc::Recv::Overwritten:
                dropped_.store(dropped_before + ring_->dropped(), std::memory_order_relaxed);
                pub_->publish(sample);
                break;
            case ipc::Recv::Empty:
                break;
            case ipc::Recv::Disconnected:
                dropped_before += ring_->dropped();
                ring_.reset();
                break;
            }
        }
    }

    std::string segment_;
    std::shared_ptr<core::Pub<T>> pub_;
    std::unique_ptr<ipc::ShmRingSubscriber<T>> ring_;
    std::atomic<std::uint64_t> dropped_{0};
    std::atomic<bool> running_{true};
    std::thread worker_; // last: starts once everything else is ready
};

} // namespace ihrs::bridge
