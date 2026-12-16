// In-process pub/sub: a node publishes its pose on "odom" at 10 Hz and a
// subscriber in the same process prints it.
#include <cmath>
#include <iostream>
#include <memory>

#include <ihrs/core/executor.hpp>
#include <ihrs/core/node.hpp>
#include <ihrs/core/publisher.hpp>
#include <ihrs/core/subscriber.hpp>

using namespace ihrs::core;

namespace {

struct Pose2DMsg : Message {
    double x{0}, y{0}, theta{0};
};

/// Dead-reckons a robot driving in a circle.
class OdometryNode : public Node {
public:
    void onUpdate(double dt) override {
        constexpr double kSpeed = 0.5;    // m/s
        constexpr double kTurnRate = 0.2; // rad/s
        theta_ += kTurnRate * dt;
        x_ += kSpeed * std::cos(theta_) * dt;
        y_ += kSpeed * std::sin(theta_) * dt;

        auto msg = std::make_shared<Pose2DMsg>();
        msg->x = x_;
        msg->y = y_;
        msg->theta = theta_;
        pub_.publish(msg);
    }

private:
    Publisher pub_{"odom"};
    double x_{0}, y_{0}, theta_{0};
};

} // namespace

int main() {
    Subscriber sub("odom", [](MessagePtr msg) {
        const auto pose = std::static_pointer_cast<Pose2DMsg>(msg);
        std::cout << "x=" << pose->x << " y=" << pose->y << " theta=" << pose->theta << std::endl;
    });

    OdometryNode odom;
    Executor exec;
    exec.addNode(&odom);
    exec.spin(10.0); // runs until Ctrl+C
}
