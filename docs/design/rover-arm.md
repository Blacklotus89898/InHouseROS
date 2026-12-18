# The rover collects rock samples with an arm

Status: proposed, 2026-12-18. Follows [the rover on hills](rover-3d-terrain.md); comes before
[automation and RL](rl-and-automation.md).

## Why

The revival plan ends with a full rover simulation: a rover and an arm in a 3D world, every
sensor a topic, everything controllable from the terminal. The rover can now map hills and
drive around what it cannot climb. This adds the arm and gives it a job: **find small rocks,
drive to them, pick them up and put them in a bin on the rover**. It exercises inverse
kinematics, perception and a physical grasp, and joins them to the driving stack that exists.

## Goals

- A 5-joint arm with a two-finger gripper on the rover in `sim3d`, its joints and gripper on
  topics, jogged from `teleop`.
- Small loose rocks on the hills, and a bin on the rover's deck.
- Rocks found from the truth or from the lidar: `--rocks truth|sensors`, like `--map`.
- A pickup that can fail like a real one: the grasp is physical (fingers, friction, weight), so
  a rock can slip; the rover notices and retries.
- Pickups **on command** (`/collect`: the nearest rock or one by id) **and automatically**
  (`collector --auto`: rocks near the route are collected on the way).
- The viewer shows the rocks (real and detected), the collector's state and the count.
- CI collects a rock in both rock modes.

## Non-goals

- A camera or depth images (later; the lidar is enough to find rocks within a few metres).
- Grasping on slopes steeper than 15 degrees, or rocks bigger than the gripper opens (15 cm).
- Motion planning around obstacles for the arm: the space above a rock is assumed clear.
- Missions, recovery beyond retrying a grasp, RL: [the next plan](rl-and-automation.md).

## Anti-goals

- No gluing the rock to the gripper (MuJoCo welds or teleports): the grasp must be able to fail.
- The arm's IK must not depend on MuJoCo: it is `ihrs::algo` code, usable on any arm of this
  shape.
- The 2D demo and the rover-on-hills behaviour stay as they are when no rocks are collected.

## Decisions (the user's)

- The arm's job is a sample collector (asked to choose between that and an arm on its own).
- Rocks are found from the truth or from the lidar, not a camera; a physical grasp.
- Both trigger modes: on command and automatic.
- Approach 1 below.

## Approaches

1. **Algorithms in InHouseROS, the rest in the demo** (chosen). The arm's IK and the rock
   detector go into `ihrs::algo` with tests and ADRs, released as v0.11.0; the scene, programs
   and pickup logic stay in the demo. Same split as the elevation map and traversability.
2. **Everything in the demo first.** Quicker, but the IK and the detector would stay untested
   by InHouseROS's sanitizer CI and not reusable.
3. **MuJoCo's own tools for the arm** (its Jacobians and controllers). Least code, but the arm's
   brain would depend on the simulator.

## Design

### InHouseROS (PR 1, v0.11.0)

**Arm IK** — `ihrs/algo/kinematics/reach_arm.hpp` (camelCase, like the rest of `kinematics`).
An arm of this shape: a waist turning about z, then shoulder, elbow and wrist pitching in one
vertical plane, then a wrist roll, then the tool. Solved exactly, not iteratively:

```cpp
struct ReachArmGeometry { double base_height, upper_arm, forearm, tool; };   // m
struct ReachArmJoints { double waist, shoulder, elbow, wrist_pitch, wrist_roll; }; // rad
struct ReachArmLimits { ReachArmJoints min, max; };
// Tool tip at `target` (arm base frame, z up), the tool pitched `tool_pitch` below horizontal
// (pi/2: straight down) and rolled `tool_roll` about itself. Elbow up. nullopt if out of
// reach or past a limit.
std::optional<ReachArmJoints> solveReach(const ReachArmGeometry&, const ReachArmLimits&,
                                         const Vector3& target, double tool_pitch,
                                         double tool_roll);
Vector3 toolTip(const ReachArmGeometry&, const ReachArmJoints&);      // forward kinematics
```

The waist points at the target; the wrist centre is the target moved back along the tool; the
shoulder and elbow solve a two-link reach to it (law of cosines); the wrist pitch makes up the
tool pitch; the roll is the tool roll minus the waist angle. Tests: forward(solve(p)) = p over
a grid of reachable points, out-of-reach and past-a-limit give nullopt, the tool points down
when asked. The untested `Arm3D` and `SixLinkArm` are left as they are (a roadmap gap).

**Rock detector** — `ihrs/algo/perception/bumps.hpp`. Small objects are bumps in a height map:
cells that rise above the ground around them.

```cpp
struct BumpParams { double min_rise = 0.04, ring_radius = 0.4, max_size = 0.3; };
struct Bump { Vector3 top; double size; int cells; };  // top: highest point; size: m across
std::vector<Bump> findBumps(const ElevationMap&, const BumpParams& = {});
```

A cell is raised when it is above the median of the known cells on a ring around it by more
than `min_rise` (the median follows a slope and ignores the bump itself). Raised cells are
grouped by 8-neighbours; groups wider than `max_size` are dropped (the big fixed rocks, ridges).
Tests: a 10 cm bump on flat and on a 15° slope is found at the right place; a bump below
`min_rise`, a 1 m dome, a plain slope and unknown cells give nothing.

ADRs: 0024 "Solve the reaching arm's IK exactly", 0025 "Find small objects as bumps in the
height map".

### Demo: the arm and rocks in `sim3d` (PR 2)

- The arm on the front of the deck: base 0.25 m ahead of the rover's centre on top of the
  chassis; upper arm 0.35 m, forearm 0.30 m, tool (wrist to fingertip centre) 0.18 m, so it
  reaches the ground 0.3 to 0.7 m ahead. Joints have position actuators; the fingers are two
  slides with a position actuator each, opening 0 to 15 cm, with touch sensors on the pads.
- A bin on the rear of the deck. The arm's "over the bin" pose is fixed joints.
- Six loose rocks (free bodies, 6 to 12 cm, 0.2 to 0.8 kg, friction like the ground), placed
  near the route; they are in the lidar's geom group, not in `/elevation_true`.
- Topics:

  | Topic | Message | Who |
  | :--- | :--- | :--- |
  | `/arm_cmd` | `ArmCommand`: 5 joint targets (rad), gripper opening (m) | mux → sim3d |
  | `/arm_state` | `ArmState`: joints, opening, pad forces (N), tool tip (rover frame) | sim3d, 50 Hz |
  | `/rocks_true` | `Rocks`: id, x, y, z, size, in_bin, up to 16 | sim3d, 2 Hz |

- `teleop` gets an arm mode (one key toggles): keys jog each joint and open or close the
  gripper, published on `/arm_teleop`. `mux` forwards `/arm_teleop` or `/arm_auto` to
  `/arm_cmd` with the same rule as driving (teleop wins for 0.5 s after its last key).
- Tests: the arm reaches a commanded `toolTip` within 2 cm in sim; holding a pose against
  gravity; teleop jogs a joint through the mux.

### Demo: finding rocks (PR 3)

- `rock_detector --source truth|sensors` publishes `/rocks` (same `Rocks` message):
  - truth: `/rocks_true` minus rocks in the bin;
  - sensors: `findBumps` on `/elevation` (from `elevation_mapper`), in world coordinates, ids
    kept by matching to the last list within 0.2 m.
- Test: driving the first leg in sensors mode detects the rocks within 3 m of the path, each
  within 5 cm of its true place.

### Demo: the collector (PR 4)

`collector [--auto]`. One pickup:

1. **Approach.** Ask the route planner for a detour: `/detour` (target x, y, an id, active). The
   planner publishes it as `/goal` (one publisher stays on `/goal`), the planners and arbiter
   plan to a point 0.5 m short of the rock, facing it; arrival within 0.15 m. When the detour
   ends, the planner resumes its route.
2. **Reach.** If the rock (latest `/rocks`) is within reach in the arm's frame: open, move above
   it (10 cm higher, tool down, rolled across the rock's long side when known), go down.
3. **Grasp.** Close until the pad forces pass 5 N or the fingers stop moving.
4. **Lift and check.** Lift 20 cm; held if the opening is above 2 cm (not closed on nothing)
   and both pads still press. Else retry from step 2, at most 2 retries, re-reading `/rocks`.
5. **Place.** Move to the over-the-bin pose, open, return to the stowed pose.

The sequence is a pure function in the demo (`collector.hpp`: state and inputs in, next state
and commands out), tested step by step without the simulator. Builder's choice whether it uses
`ihrs::algo::decision`'s `StateMachine`; a plain `enum` and `switch` is fine (my call: the
pickup is demo logic, so it does not go into InHouseROS).

Triggers:
- `/collect` (a `double`: -1 for the nearest rock, else a rock's id; from the terminal
  `ihrs topic pub /collect -1 --as f64 --segment /robot_collect`). Ignored while a pickup
  runs.
- `--auto`: after each pickup, and whenever `/rocks` changes while driving, the nearest rock
  within 2 m of the current leg (from the rover to `/goal`), not collected and not failed
  twice, is collected.
- `/collector` (`CollectorState`): state, target id, tries, collected, failed — for the viewer
  and tests. Each change is printed in plain words, like the arbiter.

The controller's tilt rule still applies; the collector does not start a reach while the
rover is tilted more than 15 degrees.

### Demo: viewer, launch and CI (PR 5)

- `viewer3d`: rocks as discs (real ones on the left, detected ones on the right, collected ones
  hollow), the target ringed, and a line under the decision panel: collector state, target,
  try, collected count.
- `run3d.sh`: `ROCKS=truth|sensors` (default sensors) and `AUTO=1`.
- `tests/collect.sh <bin> truth|sensors`: one rock 1.5 m beside the first leg; with `--auto`,
  checks via `/rocks_true` that it is in the bin within 90 simulated seconds and nothing
  tipped; then `/collect -1` on a second rock with the rover parked.
- README section, screenshot.

## Message sizes

`ArmCommand` 48 B, `ArmState` ~120 B, `Rocks` ~500 B, `CollectorState` ~40 B: small, every
rate above is cheap.

## Left to the builder

- Exact masses, friction, actuator gains, finger shapes, joint limits.
- The stowed and over-the-bin poses.
- Teleop's arm keys.
- Whether a failed reach (out of reach after arriving) re-detours once or gives up.

## Risks

- **Grasp tuning in MuJoCo** (rocks spinning out, fingers penetrating): small timestep effects;
  the plan allows a tuning task with the pickup test as the measure.
- **Detection range**: 10 cm rocks give few lidar hits beyond 3 m; auto mode only sees rocks
  close to the route, which is what it needs.
- **Rover too far or too close after arriving** (0.15 m arrival, 0.3–0.7 m reach): the
  standoff is in the middle of the reach band.
