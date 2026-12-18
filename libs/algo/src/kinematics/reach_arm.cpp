#include "ihrs/algo/kinematics/reach_arm.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace ihrs::algo::kinematics {

    namespace {

        double wrap(double a) {
            const double w = std::remainder(a, 2 * std::numbers::pi);
            return w <= -std::numbers::pi ? w + 2 * std::numbers::pi : w;
        }

        bool within(double v, double lo, double hi) { return v >= lo && v <= hi; }

    } // namespace

    ReachArmPoints reachArmPoints(const ReachArmGeometry& arm, const ReachArmJoints& q) {
        // Work in the arm's vertical plane (r along the waist's direction, z up), then turn.
        const double a1 = q.shoulder;
        const double a2 = a1 + q.elbow;
        const double a3 = a2 + q.wrist_pitch;
        const double r_elbow = arm.upper_arm * std::cos(a1);
        const double z_elbow = arm.base_height + arm.upper_arm * std::sin(a1);
        const double r_wrist = r_elbow + arm.forearm * std::cos(a2);
        const double z_wrist = z_elbow + arm.forearm * std::sin(a2);
        const double r_tip = r_wrist + arm.tool * std::cos(a3);
        const double z_tip = z_wrist + arm.tool * std::sin(a3);
        const double c = std::cos(q.waist);
        const double s = std::sin(q.waist);
        const auto at = [c, s](double r, double z) { return Vector3(r * c, r * s, z); };
        return {at(0, arm.base_height), at(r_elbow, z_elbow), at(r_wrist, z_wrist),
                at(r_tip, z_tip)};
    }

    std::optional<ReachArmJoints> solveReach(const ReachArmGeometry& arm,
                                             const ReachArmLimits& limits, const Vector3& target,
                                             double tool_pitch, double tool_roll) {
        if (!target.allFinite() || !std::isfinite(tool_pitch) || !std::isfinite(tool_roll)) {
            return std::nullopt;
        }
        const double waist = std::atan2(target.y(), target.x()); // 0 straight above or below
        const double reach = std::hypot(target.x(), target.y());
        const double tool_angle = -tool_pitch; // above horizontal
        // The wrist centre, back from the tip along the tool, relative to the shoulder pivot.
        const double dr = reach - arm.tool * std::cos(tool_angle);
        const double dz = target.z() - arm.tool * std::sin(tool_angle) - arm.base_height;
        const double a = arm.upper_arm;
        const double b = arm.forearm;
        double cos_elbow = (dr * dr + dz * dz - a * a - b * b) / (2 * a * b);
        if (std::abs(cos_elbow) > 1 + 1e-9) {
            return std::nullopt; // too far, or closer than the links can fold
        }
        cos_elbow = std::clamp(cos_elbow, -1.0, 1.0);
        const double elbow = -std::acos(cos_elbow); // elbow up
        const double shoulder =
            std::atan2(dz, dr) - std::atan2(b * std::sin(elbow), a + b * std::cos(elbow));
        const ReachArmJoints q{wrap(waist), wrap(shoulder), wrap(elbow),
                               wrap(tool_angle - shoulder - elbow), wrap(tool_roll - waist)};
        const ReachArmJoints& lo = limits.min;
        const ReachArmJoints& hi = limits.max;
        if (!within(q.waist, lo.waist, hi.waist) || !within(q.shoulder, lo.shoulder, hi.shoulder) ||
            !within(q.elbow, lo.elbow, hi.elbow) ||
            !within(q.wrist_pitch, lo.wrist_pitch, hi.wrist_pitch) ||
            !within(q.wrist_roll, lo.wrist_roll, hi.wrist_roll)) {
            return std::nullopt;
        }
        return q;
    }

} // namespace ihrs::algo::kinematics
