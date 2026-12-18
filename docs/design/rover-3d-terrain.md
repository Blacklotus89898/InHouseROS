# 3D rover on hills: design

Status: done, 2026-12-18 (demo PRs #6–#8). Step 5 of the revival plan (the arm and pick-and-place come after,
in their own design).

## Why

The demo robot drives a flat 4 m room in a 2D simulator. The goal is a full rover simulation:
a rover on real hills, with the sensors a real one has, still driven and inspected from the
terminal. Slopes make the planning question interesting: the short way may climb a hill, the
long way may go around it, and the arbiter has to weigh the two in front of the viewer.

## Goals

- A MuJoCo simulation of a four-wheeled skid-steer rover on a height-field terrain: hills,
  gentle slopes, slopes too steep to climb, a few rocks. MuJoCo handles grip, sliding and tipping.
- Sensors as topics: a 3D lidar (ray cast, no rendering), a full 6-axis IMU, the 3D pose.
- Two sources for the terrain map, picked at launch:
  - `--map truth`: the simulator publishes the real height map.
  - `--map sensors`: an elevation mapper builds the height map from the lidar as the rover
    drives; what it has not seen stays unknown.
- One traversability step turns either height map into the map the planners already use, so
  A*, PRM, RRT, RRT* and the arbiter run unchanged in shape. The arbiter's cost gains a climb
  term.
- The viewer shows the real terrain and the captured terrain side by side, with the four paths,
  the rover and the decision panel. MuJoCo's own 3D window shows the rover on the hills.
- Terminal control stays: teleop, `/sim_speed` pause and speed, `ihrs topic`, `ihrs bag`.

## Non-goals

- The arm, grasping and pick-and-place (next design).
- Cameras and depth images (need offscreen rendering; later).
- Localization error: the pose is the simulator's truth, as in the 2D demo.
- Terrain with overhangs, caves or several levels: a height map cannot hold them.
- RL.

## Anti-goals (a failure even if it works)

- MuJoCo becomes required: the 2D demo and InHouseROS must build and run without it.
- The 2D demo stops working or its tests change behaviour.
- CI needs a GPU or a display.

## Constraints

- AGENTS.md: C++20, no new mandatory dependency, minimal preset keeps building, sanitizers green.
- Messages stay fixed-size, trivially copyable structs (the SHM rings carry raw bytes).
- The demo pins `find_package(InHouseROS 0.x)` to the minor version: the algorithm PR is released
  (v0.10.0) before the demo uses it.

## Approaches

1. **Everything in the demo repo.** Fastest, but the elevation map and traversability code could
   not be reused or unit-tested inside InHouseROS.
2. **Simulator in the demo, algorithms in InHouseROS.** Chosen. Elevation map, slope and
   traversability go into `ihrs::algo` (Eigen only, tested); MuJoCo stays an optional build of
   the demo. Same split as the planners in step 3.
3. **A MuJoCo layer inside InHouseROS (`ihrs::sim`).** Most reusable, but adds an optional
   dependency to the framework and the most work, for a payoff only a second robot would show.

## Design

### InHouseROS: `ihrs::algo::perception` (PR 1, then release v0.10.0)

- `ElevationMap(width, height, resolution, origin)`: per cell a height estimate, its variance
  and a seen flag.
  - `addPoints(points)`: world-frame 3D points; each point updates its cell by a variance-weighted
    mean (variance grows with range; the builder picks the model). A cell much higher than its
    estimate takes the new point outright, so a rock is not averaged away.
  - `setHeights(...)`: fill from a known height field (the truth mode).
  - Accessors for height, variance, known.
- `traversability(const ElevationMap&, params) → TraversabilityMap`: per cell slope (from a
  plane fit over the cells within the robot's footprint), step (max height difference to
  neighbours) and a cost in 0..1; blocked if slope > `max_slope` (default 25°) or step >
  `max_step`; unknown stays unknown.
- Tests: a flat plane gives zero slope; a ramp of a known angle measures within 1°; a step
  higher than `max_step` blocks; unseen cells stay unknown; points beyond the grid are ignored.
- ADR 0023 for the representation (2.5D grid, variance-weighted fusion).

### Demo: `sim3d` (PR 2)

- New program, built only when MuJoCo is found. CMake option `IHRS_DEMO_MUJOCO` (default ON when
  found): `find_package(mujoco)`, else a script fetches the official prebuilt Linux release
  (pinned version) into `third_party/`, like `get_inhouseros.sh`.
- MJCF model generated at start-up from a seeded terrain function (sum of hills, a steep ridge
  that the straight line between two waypoints crosses, a few rocks); about 16 m × 16 m, height
  field at 0.1 m.
- Same topics as `sim`, so mux, controller, teleop, bag keep working: `/odom` (x, y, yaw),
  `/clock`, `/cmd_vel` in, `/sim_speed` in, `/imu`.
- New topics: `/pose3d` (x, y, z, roll, pitch, yaw), `/imu3d` (3 accel, 3 gyro), `/points`
  (one 3D lidar turn: 16 rings × 360 beams via `mj_multiRay`, 10 Hz, in the world frame,
  with the pose it was taken from; misses are marked, not dropped),
  `/elevation_true` (the real height map, republished once a second for late subscribers).
- Fixed 5 ms steps, sim time and speed exactly as `sim` does now.
- `--view` opens a 3D window (MuJoCo rendering in an SDL2 window) that follows the rover;
  without it the program is headless, which is what tests and CI use.
- SDL2 rather than GLFW (decided while building, 2026-12-18). GLFW is what MuJoCo's samples and
  its `simulate` app use, and is smaller. SDL2 won here because:
  - the demo's 2D viewer already needs it and CI installs it, so it adds no dependency;
  - its offscreen driver (`SDL_VIDEODRIVER=offscreen`) renders with no display, so the 3D view
    can be tested and screenshotted headless; GLFW would need EGL or OSMesa for that;
  - it reads gamepads, for driving the rover and the arm later.

  The cost is MuJoCo's ready-made UI (panels, sliders), written for GLFW. If that is wanted
  later, add GLFW as one more optional dependency for that view alone.

### Demo: mapping and planning on terrain (PR 3)

- `elevation_mapper`: `/points` → `ElevationMap` → `/elevation` (captured heights).
- `terrain_map --source truth|sensors`: the chosen height map → traversability →
  `/terrain` as a new `TerrainMap` message: 160 × 160 cells at 0.1 m, per cell a height (float)
  and a state (cost 0..100, blocked, unknown). The 2D `Map` and `/map` stay as they are.
- Planners and arbiter take `--3d`: they read `/terrain` instead of `/map`, build the same
  `Terrain` (blocked cells grown by the robot radius) from it, and take size and resolution
  from the message. Unknown cells count as free, as in the 2D demo, so the rover explores and
  replans as the captured map fills in.
  The arbiter's `cost_of` adds a climb term: metres climbed along the path (from the height
  map) times a weight, plus a steepness penalty near `max_slope`.
- Controller: slows down with pitch, and stops and reports when roll or pitch passes a tip limit
  (default 30°).
- Route of four waypoints on the terrain, one of them behind the ridge.

### Demo: viewer and launch (PR 4)

- 3D mode of the viewer: two height-shaded panes (real, captured), steep cells hatched, unknown
  cells grey; paths, rover and its heading on both; the decision panel below with a CLIMB column.
- `run.sh --3d [--map truth|sensors]` starts the 3D set; plain `run.sh` is unchanged.
- `tests/drive3d.sh`: headless at ×4, both map modes, checks the rover reaches the first
  waypoint and never tips. A CI job downloads MuJoCo and runs it.
- README section and a screenshot.

### Message sizes

`/points`: 5 760 points × 12 B ≈ 69 kB; height maps: 160 × 160 floats ≈ 100 kB. Both fit an SHM
ring with a few slots.

## Calls made while writing this (check these)

- Points are published in the world frame: the pose is the simulator's truth anyway, and it
  keeps the mapper simple.
- A new `TerrainMap` message and `/terrain` topic rather than growing `Map`, so 2D recordings and
  the 2D demo are untouched.
- Unknown cells count as free when planning, as they do now.
- Tip limit 30°, climb limit 25°, terrain 16 m × 16 m at 0.1 m.
- MuJoCo's 3D window is opt-in (`--view`); headless is the default.

## Left to the builder

- Exact MuJoCo version, rover dimensions, wheel and motor parameters, friction.
- Lidar vertical field of view and range; noise model.
- Variance model in the elevation map; traversability weights; climb weight in the arbiter.
- Viewer pixel layout.
