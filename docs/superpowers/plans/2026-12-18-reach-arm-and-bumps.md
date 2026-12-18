# Reaching arm IK and bump detection Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** `ihrs::algo` gains an exact IK for a 5-joint reaching arm and a detector for small
objects as bumps in an `ElevationMap`, tested, ready to release as v0.11.0.

**Architecture:** Two free-function headers. `kinematics/reach_arm.hpp`: geometry, joints and
limits structs, `solveReach` (closed form: waist yaw, two-link law of cosines, wrist makes up
the tool pitch) and `reachArmPoints` (forward kinematics). `perception/bumps.hpp`:
`findBumps` compares each known cell to the median of a ring of cells around it, groups raised
cells by 8-neighbours and drops groups too wide to be a small object.

**Tech Stack:** C++20, Eigen (bundled), GTest.

**Spec:** `docs/design/rover-arm.md`, section "InHouseROS (PR 1, v0.11.0)". PR 1 of five; PRs
2–5 (demo repo) get their own plans.

## Global Constraints

- C++20, no new dependency; the `minimal` preset keeps building.
- `ihrs::algo` naming: camelCase functions, as in `kinematics` and `perception`; namespaces
  `ihrs::algo::kinematics` and `ihrs::algo::perception`.
- Frames: z up. Arm base frame: origin at the waist axis on the mount, x forward.
- debug, sanitize and tsan presets build and pass; clang-format; lines ≤ 100 columns.
- ADR 0024 "Solve the reaching arm's IK exactly", ADR 0025 "Find small objects as bumps in the
  height map" (template 0000); architecture.md and roadmap updated.
- The release itself (v0.11.0) needs the user's OK: not part of this plan.

## Review Focus

- Target straight above or below the waist axis (x = y = 0): `atan2(0, 0)` gives waist 0; the
  result must still satisfy forward(solve(p)) = p or be nullopt, never NaN. Test in Task 1.
- Target exactly at full stretch (cos of the elbow = ±1 within rounding): clamp, no NaN from
  `acos(1 + 1e-16)`. Test in Task 1.
- Non-finite target or pitch: nullopt. Test in Task 1.
- Bumps next to unknown cells or the map's edge: too few known ring cells → the cell is not
  judged (no false bumps along the edge of what the lidar saw). Test in Task 2.
- A map with every cell unknown, or 1 × 1: empty result, no crash. Test in Task 2.

---

### Task 1: Reaching arm IK

**Files:**
- Create: `libs/algo/include/ihrs/algo/kinematics/reach_arm.hpp`,
  `libs/algo/src/kinematics/reach_arm.cpp`
- Test: `tests/algo/test_reach_arm.cpp`, registered in `tests/CMakeLists.txt`
  (`ihrs_algo_tests` list)

**Interfaces:**
- Produces:
  ```cpp
  namespace ihrs::algo::kinematics {
  struct ReachArmGeometry { double base_height, upper_arm, forearm, tool; };      // m
  struct ReachArmJoints { double waist, shoulder, elbow, wrist_pitch, wrist_roll; }; // rad
  struct ReachArmLimits { ReachArmJoints min, max; };
  struct ReachArmPoints { Vector3 shoulder, elbow, wrist, tip; };
  ReachArmPoints reachArmPoints(const ReachArmGeometry&, const ReachArmJoints&);
  std::optional<ReachArmJoints> solveReach(const ReachArmGeometry&, const ReachArmLimits&,
                                           const Vector3& target, double tool_pitch,
                                           double tool_roll);
  }
  ```
- Conventions (document them in the header): waist about z, 0 along +x. Shoulder: upper arm's
  angle above horizontal. Elbow: forearm relative to upper arm (negative bends down). Wrist
  pitch: tool relative to forearm. Tool's absolute angle = shoulder + elbow + wrist_pitch =
  −tool_pitch (tool_pitch π/2 points straight down). Wrist roll = tool_roll − waist (the
  tool's roll in the base frame). Elbow up: elbow ≤ 0. Shoulder pivot at (0, 0, base_height).
  Joint results wrapped to (−π, π] before the limit check.

- [x] **Step 1: failing tests** (`ReachArm.*`), geometry {0.1, 0.35, 0.30, 0.18}, limits
  waist ±π, shoulder [−0.5, 2.5], elbow [−2.8, 0], wrist_pitch [−2.5, 2.5], roll ±π:
  - `ForwardOfSolveIsTarget`: for ρ in {0.3, 0.45, 0.6, 0.7}, z in {−0.35, −0.2, 0, 0.2},
    yaw in {−2, −0.5, 0, 1, 3}: target = (ρ cos yaw, ρ sin yaw, z), pitch π/2, roll 0.3 →
    has value, `reachArmPoints(...).tip` within 1e-9 of target.
  - `ToolPointsDown`: tip − wrist = (0, 0, −0.18) within 1e-9 for pitch π/2.
  - `ElbowUp`: the elbow is above the line from shoulder to wrist.
  - `RollIsInBaseFrame`: waist + wrist_roll = tool_roll (wrapped).
  - `OutOfReachIsNullopt`: target (2, 0, 0) → nullopt; (0.01, 0, 0.1) pitch π/2 (wrist centre
    inside the shoulder's dead zone or past a limit) → nullopt or a valid answer, never NaN.
  - `PastALimitIsNullopt`: shoulder max set to 0.2 and a target needing more → nullopt.
  - `FullStretch`: target exactly at upper + forearm + tool along +x at shoulder height with
    pitch 0 → value, elbow 0 within 1e-9, no NaN.
  - `StraightBelow`: target (0, 0, −0.3), pitch π/2 → nullopt or forward(solution) = target.
  - `NonFiniteIsNullopt`: NaN in the target or the pitch → nullopt.
- [x] **Step 2:** `cmake --build --preset debug -j && ctest --preset debug -R ReachArm`
  Expected: build fails (no header).
- [x] **Step 3:** implement (closed form as in the Architecture line; clamp the elbow's cosine to
  [−1, 1] only when within 1e-9 of it, otherwise nullopt).
- [x] **Step 4:** same command. Expected: all `ReachArm.*` pass.
- [x] **Step 5: Commit** `feat: exact IK for a reaching arm`.

### Task 2: Bumps in a height map

**Files:**
- Create: `libs/algo/include/ihrs/algo/perception/bumps.hpp`,
  `libs/algo/src/perception/bumps.cpp`
- Test: `tests/algo/test_bumps.cpp`, registered in `tests/CMakeLists.txt`

**Interfaces:**
- Consumes: `ElevationMap` (existing: `getWidth/getHeight/getResolution/getOrigin`,
  `isKnown`, `height`, `setHeights`).
- Produces:
  ```cpp
  namespace ihrs::algo::perception {
  struct BumpParams {
      double min_rise = 0.04;    // m above the ring's median
      double ring_radius = 0.4;  // m; the ring is the cells between ring_radius - 2 res and it
      double max_size = 0.3;     // m across; wider groups are not small objects
      int min_ring_cells = 6;    // known ring cells needed to judge a cell
  };
  struct Bump { Vector3 top; double size; int cells; }; // top: highest cell centre, its height
  std::vector<Bump> findBumps(const ElevationMap&, const BumpParams& = {});
  }
  ```
  Size = largest distance between two cell centres of the group + resolution. Results sorted by
  `top` x, then y (stable output for tests and ids).

- [x] **Step 1: failing tests** (`Bumps.*`) on 6 × 6 m maps at 0.1 m, origin (−3, −3):
  - `FindsABumpOnFlat`: flat 0, cells (30,30),(31,30),(30,31),(31,31) at 0.1 → one bump,
    top within 0.1 of (0.05, 0.05) and z 0.1, size ≤ 0.25, cells 4.
  - `FindsABumpOnASlope`: plane z = tan(15°)·x plus the same 4 cells raised by 0.1 → one bump
    at the same x, y.
  - `IgnoresASmallRise`: the 4 cells raised by 0.03 → none.
  - `IgnoresAWideDome`: dome of 1 m radius, 0.3 high → none.
  - `IgnoresAPlainSlope`: z = tan(20°)·x → none.
  - `NeedsKnownRing`: a raised cell whose ring is all unknown (NaN) except 3 cells → none.
  - `EmptyAndTinyMaps`: all unknown → none; a 1 × 1 map → none.
  - `TwoBumpsSorted`: two separate bumps → two results, sorted by x.
- [x] **Step 2:** `ctest --preset debug -R Bumps` after build. Expected: build fails.
- [x] **Step 3:** implement: per known cell, collect known ring heights, need
  `min_ring_cells`, raised if height − median > `min_rise`; flood-fill raised cells (8-way);
  measure; drop groups with size > `max_size`.
- [x] **Step 4:** Expected: all `Bumps.*` pass.
- [x] **Step 5: Commit** `feat: find small objects as bumps in a height map`.

### Task 3: Docs and full checks

**Files:**
- Create: `docs/adr/0024-solve-reaching-arm-ik-exactly.md`,
  `docs/adr/0025-find-small-objects-as-bumps.md`
- Modify: `docs/architecture.md` (one paragraph per feature, next to the elevation map's),
  `docs/roadmap.md` (Known gaps: `Arm3D` and `SixLinkArm` have no tests),
  `docs/adr/README.md` if it lists ADRs.

- [x] **Step 1:** write both ADRs (context, decision, consequences; the alternatives from the
  design: iterative IK, MuJoCo's tools; raw-point clustering, a camera).
- [x] **Step 2:** clang-format the new files; debug, sanitize, tsan, minimal presets build;
  ctest debug, sanitize, tsan. Expected: all pass.
- [x] **Step 3: Commit** `docs: ADRs for the reaching arm and bumps`; push `feat/reach-arm`,
  open the PR (design and this plan included), wait for CI, merge (InHouseROS PRs may be
  merged). Ask the user before releasing v0.11.0.
