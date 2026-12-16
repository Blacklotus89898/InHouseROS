// In-process pub/sub: a node publishes its pose on "/odom" at 10 Hz and a
// subscriber in the same process prints it.
#include <cmath>
#include <iostream>
#include <memory>

#include <ihrs/core/context.hpp>
#include <ihrs/core/executor.hpp>
#include <ihrs/core/node.hpp>
#include <ihrs/core/typed.hpp>

using namespace ihrs::core;

namespace {

struct Pose2D {
    double x{0}, y{0}, theta{0};
};

/// Dead-reckons a robot driving in a circle.
class OdometryNode : public Node {
public:
    explicit OdometryNode(const NodeHandle& node) : pub_(node.create_publisher<Pose2D>("/odom")) {}

    void on_update(double dt) override {
        constexpr double kSpeed = 0.5;    // m/s
        constexpr double kTurnRate = 0.2; // rad/s
        pose_.theta += kTurnRate * dt;
        pose_.x += kSpeed * std::cos(pose_.theta) * dt;
        pose_.y += kSpeed * std::sin(pose_.theta) * dt;
        pub_->publish(pose_);
    }

private:
    std::shared_ptr<Pub<Pose2D>> pub_;
    Pose2D pose_;
};

} // namespace

int main() {
    Context ctx;
    const NodeHandle node = ctx.create_node("odometry");
    const auto sub = node.create_subscriber<Pose2D>("/odom", [](const Pose2D& pose) {
        std::cout << "x=" << pose.x << " y=" << pose.y << " theta=" << pose.theta << std::endl;
    });

    OdometryNode odom(node);
    Executor exec(ctx);
    exec.add_node(&odom);
    exec.spin(10.0); // runs until Ctrl+C
}
