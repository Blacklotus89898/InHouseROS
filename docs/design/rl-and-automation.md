# Later: automation and RL for the 3D rover

Status: plan for later, 2026-12-18. Comes after the rover on hills
([design](rover-3d-terrain.md)), the arm and pick-and-place. Nothing here is built yet; each part
gets its own design and ADRs when it starts.

## Where this fits

1. Rover on hills: done.
2. An arm on the rover, inverse kinematics and motion planning: done.
3. Pick-and-place: find an object, drive to it, pick it up, put it down elsewhere: done
   (rocks into the bin; lidar pickups still miss sometimes).
4. **Automation**: run experiments and missions without anyone at the keyboard (below).
5. **RL** for one narrow job, trained outside InHouseROS (below).

Automation comes before RL because RL needs it: a policy is trained and judged over thousands of
unattended runs on many terrains, and needs the same runner and metrics as the classical stack,
so the two can be compared.

## Automation

Two kinds, built in this order.

### A. Scenario runner (experiments)

Runs the whole stack headless, many times, and writes down what happened.

Built in the demo (PRs #21 and #22, its `docs/design/scenarios.md`): `sim3d --seed`,
`scenario <file>` (one run, one CSV row) and `scripts/sweep.sh` (many seeds side by side). It
differs from the sketch below in three ways: a fresh stack per run instead of a `/sim_reset`
topic (every mapper and planner keeps state); no bag and no planner settings in the file yet;
and the nightly CI sweep is still to come. The sketch as first written:

- A scenario is a small file: terrain seed, route or goal, map mode (`truth` or `sensors`),
  planner and arbiter settings, sim speed, a time limit.
- `scenarios run <files...>` starts the programs (like `run.sh --3d`), runs `sim3d` at x4, records
  a bag with `ihrs bag record`, stops at success, tip-over or timeout, and appends one line of
  metrics to a CSV: reached or not, time, distance, metres climbed, maximum roll and pitch,
  how often each planner won, replans.
- `sim3d` gains `--seed` (terrain) and a `/sim_reset` topic so one process can run many
  scenarios.
- A sweep: the same route over 50 seeds, both map modes. It answers questions such as "does the
  climb weight make the arbiter safer?" with numbers instead of one run on screen.
- A nightly CI job runs a short sweep and fails if the success rate drops.

### B. Missions (the robot works unattended)

A `mission` program runs a list of steps and reports progress, so the rover and arm can do a
job without teleop.

- Steps: `drive_to x y`, `scan`, `pick <object>`, `place x y z`, `wait s`, `return`.
- Written as a short text file, sent with `ihrs topic pub /mission`, or replaced live; status on
  `/mission_status` (current step, done, failed and why).
- Built on `ihrs::algo::decision` (the FSM), with recovery steps: no path → back off and replan;
  tipping → stop and call for help; pick failed → retry from a new angle, then skip.
- Pause, resume and abort from the terminal, through the same mux that lets teleop take over.

## RL

### The question it answers

Inverse kinematics and planners handle reaching and routing well. RL is worth it where a model
is hard to write by hand. One narrow job, chosen when this starts; two candidates:

- **Driving over rough ground** (recommended first): a local controller that sees a patch of the
  height map, the IMU and the next waypoint, and sets wheel speeds. It can learn to slow down on
  side slopes, take a ridge at an angle and avoid tipping. It slots in next to the classical
  controller, and the arbiter's panel can show both and which one is driving.
- **Grasping irregular rocks**: harder (contacts, many shapes); better after the arm exists.

### How

- Training happens outside InHouseROS, in Python, with MuJoCo's Python bindings and a
  Gymnasium environment (PPO or SAC from an existing library; MJX on a GPU if many parallel
  environments are needed).
- The same model: `sim3d --dump-model rover.xml` writes the MJCF that `rover_model.hpp`
  generates, so training and the demo simulate the identical rover.
- Domain randomization: terrain seed, friction, mass, motor strength, sensor noise, so the policy
  does not overfit one world.
- Deployment: a small `rl_driver` program loads the trained network and publishes
  `/cmd_vel_rl`; the mux or the arbiter chooses it. A small MLP runs in C++ with Eigen from
  exported weights, so no new dependency; ONNX Runtime only if the network outgrows that.
- Evaluation with the scenario runner: the same seeds for the RL driver and the classical
  controller, compared on success, time, climb and tip-overs.

### Not planned

- RL inside the InHouseROS libraries.
- End-to-end RL from lidar to wheels for the whole route: the planners and the arbiter stay, RL
  replaces one local piece.

## Open questions (for when this starts)

- Which RL job first: rough-ground driving (recommended) or grasping.
- Whether missions need a file format beyond a plain list of steps (for example branches or
  loops), or a behaviour tree.
- Where the Python training code lives: a folder of the demo repo, or its own repo.
