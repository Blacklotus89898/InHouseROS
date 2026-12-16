#include <ihrs/core/broker.hpp>
#include <ihrs/core/context.hpp>
#include <ihrs/core/message.hpp>
#include <ihrs/core/typed.hpp>

#include <gtest/gtest.h>

#include <memory>

using namespace ihrs::core;

namespace {

/// A context of its own, with a node to create endpoints.
class BrokerTest : public ::testing::Test {
protected:
    Context ctx;
    NodeHandle node = ctx.create_node("test");
    Broker& broker = ctx.broker();
};

} // namespace

TEST_F(BrokerTest, DeliversMessageToSubscriber) {
    int received = 0;
    const auto sub = node.create_subscriber<int>("/t", [&](const int& v) { received = v; });
    node.create_publisher<int>("/t")->publish(7);
    EXPECT_EQ(received, 0); // only queued so far
    broker.spinOnce();
    EXPECT_EQ(received, 7);
}

TEST_F(BrokerTest, IgnoresOtherTopics) {
    int calls = 0;
    const auto sub = node.create_subscriber<int>("/other", [&](const int&) { ++calls; });
    node.create_publisher<int>("/t")->publish(1);
    broker.spinOnce();
    EXPECT_EQ(calls, 0);
}

TEST_F(BrokerTest, SupportsMultipleSubscribers) {
    int calls = 0;
    const auto a = node.create_subscriber<int>("/t", [&](const int&) { ++calls; });
    const auto b = node.create_subscriber<int>("/t", [&](const int&) { ++calls; });
    node.create_publisher<int>("/t")->publish(1);
    broker.spinOnce();
    EXPECT_EQ(calls, 2);
}

TEST_F(BrokerTest, IgnoresNullMessages) {
    int calls = 0;
    const auto token = broker.subscribe("/t", [&](MessagePtr) { ++calls; });
    broker.publish("/t", nullptr);
    broker.spinOnce();
    EXPECT_EQ(calls, 0);
    broker.unsubscribe("/t", token);
}

TEST_F(BrokerTest, DestroyedSubscriberGetsNothing) {
    int calls = 0;
    const auto pub = node.create_publisher<int>("/t");
    {
        const auto sub = node.create_subscriber<int>("/t", [&](const int&) { ++calls; });
        pub->publish(1);
        broker.spinOnce();
        EXPECT_EQ(calls, 1);
    }
    pub->publish(2);
    broker.spinOnce();
    EXPECT_EQ(calls, 1);
}

TEST_F(BrokerTest, BoundedQueueDropsOldest) {
    broker.setMaxPending(2);
    int calls = 0;
    int last = 0;
    const auto sub = node.create_subscriber<int>("/t", [&](const int& v) {
        ++calls;
        last = v;
    });
    const auto pub = node.create_publisher<int>("/t");
    for (int i = 1; i <= 4; ++i) {
        pub->publish(i);
    }
    EXPECT_EQ(broker.pendingCount(), 2u);
    EXPECT_EQ(broker.droppedCount(), 2u);
    broker.spinOnce();
    EXPECT_EQ(calls, 2);
    EXPECT_EQ(last, 4);
}

TEST_F(BrokerTest, TokensAreIndependent) {
    int a_calls = 0;
    int b_calls = 0;
    const auto a = broker.subscribe("/t", [&](MessagePtr) { ++a_calls; });
    const auto b = broker.subscribe("/t", [&](MessagePtr) { ++b_calls; });
    broker.unsubscribe("/t", a);
    broker.publish("/t", std::make_shared<Message>());
    broker.spinOnce();
    EXPECT_EQ(a_calls, 0);
    EXPECT_EQ(b_calls, 1);
    broker.unsubscribe("/t", b);
}

// Regression: a message queued before the subscriber is destroyed must not be
// delivered afterwards (the callback may reference the destroyed owner).
TEST_F(BrokerTest, PendingMessageNotDeliveredAfterSubscriberDestroyed) {
    struct Owner {
        int value = 42;
        std::shared_ptr<Sub<int>> sub;
    };
    int calls = 0;
    auto owner = std::make_unique<Owner>();
    owner->sub = node.create_subscriber<int>(
        "/t", [raw = owner.get(), &calls](const int&) { calls += raw->value; });

    node.create_publisher<int>("/t")->publish(1);
    owner.reset(); // with a message still queued
    broker.spinOnce();
    EXPECT_EQ(calls, 0);
}

// A callback may unsubscribe a sibling that still has a message queued in
// the same spinOnce() batch; the sibling must not be called.
TEST_F(BrokerTest, UnsubscribeDuringDispatchSkipsQueuedSibling) {
    int b_calls = 0;
    std::shared_ptr<Sub<int>> b;
    const auto a = node.create_subscriber<int>("/t", [&](const int&) { b.reset(); });
    b = node.create_subscriber<int>("/t", [&](const int&) { ++b_calls; });
    node.create_publisher<int>("/t")->publish(1);
    broker.spinOnce();
    EXPECT_EQ(b_calls, 0);
}
