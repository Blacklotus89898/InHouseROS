#pragma once

#include <ihrs/core/event_source.hpp>
#include <ihrs/core/typed.hpp>
#include <ihrs/ipc/shm_ring.hpp>

#include <algorithm>
#include <atomic>
#include <bit>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>

namespace ihrs::bridge {

/// Writes every message of a typed topic into a shared-memory ring.
///
/// The write happens inside Pub<T>::publish(), so it needs no executor and
/// never waits for readers. `qos.depth` sets how many samples the ring keeps,
/// rounded up to a power of two (at least 2).
template <typename T>
class ShmRingTopicSink final {
public:
    ShmRingTopicSink(core::NodeHandle node, const std::string& topic, const std::string& segment,
                     const core::QoS& qos = {})
        : sub_(node.create_direct_subscriber<T>(
              topic,
              [out = std::make_shared<Output>(segment,
                                              std::bit_ceil(std::max<std::size_t>(qos.depth, 2)),
                                              topic)](const T& v) {
                  std::lock_guard<std::mutex> lock(out->mutex);
                  out->ring.publish(v);
              },
              qos)) {}

    ShmRingTopicSink(const ShmRingTopicSink&) = delete;
    ShmRingTopicSink& operator=(const ShmRingTopicSink&) = delete;

private:
    /// Owned by the callback, so a publish() that is still running on another
    /// thread when the sink is destroyed can finish.
    struct Output {
        Output(const std::string& segment, std::size_t capacity, const std::string& topic)
            : ring(segment, capacity, topic) {}
        std::mutex mutex; // any thread may publish; a ring has one writer
        ipc::ShmRingPublisher<T> ring;
    };

    std::shared_ptr<core::Sub<T>> sub_;
};

/// Publishes every sample of a shared-memory ring on a typed topic.
///
/// The executor that runs the node's callbacks sleeps on the ring and reads it
/// itself. While there is no publisher, at first or after it went away, the
/// source looks for one every 50 ms. The constructor throws std::runtime_error
/// if there is one but its ring cannot be used, such as one of another type size;
/// with a publisher like that arriving later, connected() stays false.
///
/// With ipc::Start::Latest it first publishes the newest sample that is already
/// in the ring, for each publisher it finds. Create the topic's subscribers
/// before the source, or they miss it.
template <typename T>
class ShmRingTopicSource final {
public:
    ShmRingTopicSource(core::NodeHandle node, const std::string& topic, std::string segment,
                       ipc::Start start = ipc::Start::Next)
        : node_(std::move(node)),
          input_(std::make_shared<Input>(node_.create_publisher<T>(topic), std::move(segment),
                                         start)) {
        node_.add_source(input_);
    }

    ~ShmRingTopicSource() { node_.remove_source(input_); }

    ShmRingTopicSource(const ShmRingTopicSource&) = delete;
    ShmRingTopicSource& operator=(const ShmRingTopicSource&) = delete;

    /// Whether a publisher is there.
    [[nodiscard]] bool connected() const { return input_->connected(); }

    /// Samples lost because the executor was too slow.
    [[nodiscard]] std::uint64_t dropped() const noexcept { return input_->dropped(); }

private:
    class Input final : public core::EventSource {
    public:
        Input(std::shared_ptr<core::Pub<T>> pub, std::string segment, ipc::Start start)
            : segment_(std::move(segment)),
              start_(start),
              pub_(std::move(pub)) {
            try {
                ring_ = attach();
            } catch (const ipc::NoPublisherError&) {
                // check_publisher() keeps looking
            }
        }

        Watch watch() override {
            std::lock_guard<std::mutex> lock(mutex_);
            Watch w;
            w.check_at = check_at_;
            if (ring_ != nullptr) {
                w.word = {ring_, &ring_->wake_word()};
                w.seen = w.word->load(std::memory_order_acquire);
                w.ready = ring_->has_new();
            }
            return w;
        }

        void dispatch() override {
            T sample{};
            for (int i = 0; i < kBatch && take(sample); ++i) {
                pub_->publish(sample); // without the lock: may run direct subscribers
            }
            check_publisher();
        }

        [[nodiscard]] bool connected() {
            std::lock_guard<std::mutex> lock(mutex_);
            return ring_ != nullptr;
        }

        [[nodiscard]] std::uint64_t dropped() const noexcept {
            return dropped_.load(std::memory_order_relaxed);
        }

    private:
        using Ring = ipc::ShmRingSubscriber<T>;
        using Clock = std::chrono::steady_clock;

        static constexpr int kBatch = 64; // per dispatch(), so others get a turn
        static constexpr std::chrono::milliseconds kCheckPeriod{50};

        /// Null if the publisher is dead; throws like ShmRingSubscriber.
        [[nodiscard]] std::shared_ptr<Ring> attach() const {
            auto ring = std::make_shared<Ring>(segment_, std::chrono::milliseconds(0), start_);
            return ring->publisher_alive() ? ring : nullptr;
        }

        bool take(T& sample) {
            std::lock_guard<std::mutex> lock(mutex_);
            if (ring_ == nullptr) {
                return false;
            }
            const ipc::Recv r = ring_->try_receive(sample);
            if (r == ipc::Recv::Overwritten) {
                dropped_.store(dropped_before_ + ring_->dropped(), std::memory_order_relaxed);
            }
            return r != ipc::Recv::Empty;
        }

        /// Every kCheckPeriod: lets go of a dead publisher's ring, or looks for
        /// a new one.
        void check_publisher() {
            std::lock_guard<std::mutex> lock(mutex_);
            const auto now = Clock::now();
            if (now < check_at_) {
                return;
            }
            check_at_ = now + kCheckPeriod;
            if (ring_ == nullptr) {
                try {
                    ring_ = attach();
                } catch (const std::runtime_error&) {
                    // none yet, or not a usable one
                }
            } else if (!ring_->publisher_alive() && !ring_->has_new()) {
                dropped_before_ += ring_->dropped();
                ring_.reset();
            }
        }

        const std::string segment_;
        const ipc::Start start_;
        const std::shared_ptr<core::Pub<T>> pub_;
        std::mutex mutex_; // guards the members below, except dropped_
        std::shared_ptr<Ring> ring_;
        std::uint64_t dropped_before_ = 0; // by rings of earlier publishers
        Clock::time_point check_at_ = Clock::now() + kCheckPeriod;
        std::atomic<std::uint64_t> dropped_{0};
    };

    core::NodeHandle node_;
    std::shared_ptr<Input> input_;
};

} // namespace ihrs::bridge
