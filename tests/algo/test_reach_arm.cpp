#include <ihrs/algo/kinematics/reach_arm.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <numbers>

using ihrs::algo::Vector3;
using namespace ihrs::algo::kinematics;

namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kDown = kPi / 2;
const ReachArmGeometry kArm{0.1, 0.35, 0.30, 0.18};
const ReachArmLimits kLimits{{-kPi, -0.5, -2.8, -2.5, -kPi}, {kPi, 2.5, 0.0, 2.5, kPi}};

bool finite(const ReachArmJoints& q) {
    return std::isfinite(q.waist) && std::isfinite(q.shoulder) && std::isfinite(q.elbow) &&
           std::isfinite(q.wrist_pitch) && std::isfinite(q.wrist_roll);
}

double wrapped(double a) { return std::remainder(a, 2 * kPi); }

} // namespace

TEST(ReachArm, ForwardOfSolveIsTarget) {
    // All reachable: the wrist centre stays within 0.65 m (upper arm + forearm) of the shoulder.
    for (double rho : {0.3, 0.45, 0.55}) {
        for (double z : {-0.35, -0.2, 0.0, 0.2}) {
            for (double yaw : {-2.0, -0.5, 0.0, 1.0, 3.0}) {
                const Vector3 target(rho * std::cos(yaw), rho * std::sin(yaw), z);
                const auto q = solveReach(kArm, kLimits, target, kDown, 0.3);
                ASSERT_TRUE(q.has_value()) << rho << " " << z << " " << yaw;
                EXPECT_LT((reachArmPoints(kArm, *q).tip - target).norm(), 1e-9);
            }
        }
    }
}

TEST(ReachArm, ToolPointsDown) {
    const auto q = solveReach(kArm, kLimits, Vector3(0.5, 0.2, -0.3), kDown, 0);
    ASSERT_TRUE(q.has_value());
    const ReachArmPoints p = reachArmPoints(kArm, *q);
    EXPECT_LT((p.tip - p.wrist - Vector3(0, 0, -0.18)).norm(), 1e-9);
}

TEST(ReachArm, ElbowUp) {
    const auto q = solveReach(kArm, kLimits, Vector3(0.5, 0, -0.3), kDown, 0);
    ASSERT_TRUE(q.has_value());
    const ReachArmPoints p = reachArmPoints(kArm, *q);
    // Height of the shoulder-wrist line where the elbow is, measured along the reach.
    const double reach = std::hypot(p.elbow.x(), p.elbow.y());
    const double from = std::hypot(p.shoulder.x(), p.shoulder.y());
    const double to = std::hypot(p.wrist.x(), p.wrist.y());
    const double line_z =
        p.shoulder.z() + (p.wrist.z() - p.shoulder.z()) * (reach - from) / (to - from);
    EXPECT_GT(p.elbow.z(), line_z);
    EXPECT_LE(q->elbow, 0.0);
}

TEST(ReachArm, RollIsInBaseFrame) {
    const auto q = solveReach(kArm, kLimits, Vector3(0.3, 0.4, -0.2), kDown, 0.7);
    ASSERT_TRUE(q.has_value());
    EXPECT_NEAR(wrapped(q->waist + q->wrist_roll - 0.7), 0.0, 1e-9);
}

TEST(ReachArm, OutOfReachIsNullopt) {
    EXPECT_FALSE(solveReach(kArm, kLimits, Vector3(2, 0, 0), kDown, 0).has_value());
    const auto close = solveReach(kArm, kLimits, Vector3(0.01, 0, 0.1), kDown, 0);
    if (close) {
        EXPECT_TRUE(finite(*close));
        EXPECT_LT((reachArmPoints(kArm, *close).tip - Vector3(0.01, 0, 0.1)).norm(), 1e-9);
    }
}

TEST(ReachArm, PastALimitIsNullopt) {
    ReachArmLimits tight = kLimits;
    tight.max.shoulder = 0.2;
    // High and close: the upper arm must point well above 0.2 rad.
    EXPECT_FALSE(solveReach(kArm, tight, Vector3(0.3, 0, 0.3), kDown, 0).has_value());
}

TEST(ReachArm, FullStretch) {
    const double length = 0.35 + 0.30 + 0.18;
    const auto q = solveReach(kArm, kLimits, Vector3(length, 0, 0.1), 0.0, 0);
    ASSERT_TRUE(q.has_value());
    EXPECT_TRUE(finite(*q));
    EXPECT_NEAR(q->elbow, 0.0, 1e-6);
    EXPECT_LT((reachArmPoints(kArm, *q).tip - Vector3(length, 0, 0.1)).norm(), 1e-9);
}

TEST(ReachArm, StraightBelow) {
    const auto q = solveReach(kArm, kLimits, Vector3(0, 0, -0.3), kDown, 0);
    if (q) {
        EXPECT_TRUE(finite(*q));
        EXPECT_LT((reachArmPoints(kArm, *q).tip - Vector3(0, 0, -0.3)).norm(), 1e-9);
    }
}

TEST(ReachArm, NonFiniteIsNullopt) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(solveReach(kArm, kLimits, Vector3(nan, 0, 0), kDown, 0).has_value());
    EXPECT_FALSE(solveReach(kArm, kLimits, Vector3(0.5, 0, 0), nan, 0).has_value());
    EXPECT_FALSE(solveReach(kArm, kLimits, Vector3(0.5, 0, 0), kDown, nan).has_value());
}
