# 0024. Solve the reaching arm's IK exactly

- Status: Accepted
- Date: 2026-12-18

## Context

The demo rover gets an arm that picks up rocks ([design](../design/rover-arm.md)). It must put
its fingertips over a rock, pointing down and turned to match it, every time and fast. The
library already has `Arm3D` (3 joints, cyclic coordinate descent) and `SixLinkArm` (6 joints,
Jacobian steps). Both are iterative, untested, and `Arm3D` uses a y-up frame.

## Decision

`ihrs::algo::kinematics::solveReach` solves one arm shape in closed form: a waist turning
about z, then a shoulder, an elbow and a wrist pitching in one vertical plane, then a wrist
roll. The waist points at the target; the wrist centre is the target moved back along the
tool; the law of cosines gives the shoulder and elbow (elbow up); the wrist pitch makes up the
tool's pitch and the roll its turn. It returns nothing when the target is out of reach, a joint
would pass a limit or an input is not finite. `reachArmPoints` is the forward kinematics, used
by the tests and by viewers.

## Alternatives considered

- Reuse `SixLinkArm`'s Jacobian steps: general, but may stop short or flip between solutions,
  and it needs a starting guess and a tolerance.
- MuJoCo's Jacobians in the demo: no new library code, but the arm's brain would depend on the
  simulator.

## Consequences

Answers are exact, repeatable and cheap, so a controller can re-solve every cycle. Only this
shape is covered: an arm with an offset wrist or a sixth joint needs another solver. `Arm3D`
and `SixLinkArm` stay as they were (a known gap: untested).
