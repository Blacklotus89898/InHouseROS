#pragma once
#include <optional>
#include "ihrs/algo/common/types.hpp"

namespace ihrs::algo::kinematics {

    /// A reaching arm: a waist turning about z, then a shoulder, an elbow and a wrist pitching
    /// in one vertical plane, then a wrist roll and the tool. Lengths in metres. The base frame
    /// has z up and x forward; the shoulder pivot is at (0, 0, base_height).
    struct ReachArmGeometry {
        double base_height; ///< from the base to the shoulder pivot
        double upper_arm;   ///< shoulder to elbow
        double forearm;     ///< elbow to wrist
        double tool;        ///< wrist to the tool tip (between the fingertips)
    };

    /// Joint angles in radians.
    /// - waist: about z, 0 along +x.
    /// - shoulder: the upper arm's angle above horizontal.
    /// - elbow: the forearm relative to the upper arm; negative bends down (elbow up).
    /// - wrist_pitch: the tool relative to the forearm. The tool's angle above horizontal is
    ///   shoulder + elbow + wrist_pitch.
    /// - wrist_roll: about the tool; the tool's roll in the base frame is waist + wrist_roll.
    struct ReachArmJoints {
        double waist, shoulder, elbow, wrist_pitch, wrist_roll;
    };

    struct ReachArmLimits {
        ReachArmJoints min, max;
    };

    /// Where each joint is, in the base frame.
    struct ReachArmPoints {
        Vector3 shoulder, elbow, wrist, tip;
    };

    /// Forward kinematics.
    ReachArmPoints reachArmPoints(const ReachArmGeometry& arm, const ReachArmJoints& q);

    /// The joints that put the tool tip at `target` (base frame), the tool pitched
    /// `tool_pitch` below horizontal (pi/2: straight down) and rolled `tool_roll` in the base
    /// frame, with the elbow up. Solved exactly. Angles are wrapped to (-pi, pi]. nullopt if
    /// the target is out of reach, a joint would pass a limit, or an input is not finite.
    std::optional<ReachArmJoints> solveReach(const ReachArmGeometry& arm,
                                             const ReachArmLimits& limits, const Vector3& target,
                                             double tool_pitch, double tool_roll);

} // namespace ihrs::algo::kinematics
