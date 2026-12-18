# Elevation map and traversability Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add a 2.5D elevation map built from 3D points, and a traversability analysis
(slope, step, cost, blocked) on top of it, to `ihrs::algo::perception`.

**Architecture:** `ElevationMap` keeps per cell a height, a variance and whether it was seen;
points fuse by variance-weighted mean, a clearly higher point replaces the estimate.
`traversability()` fits a plane over the footprint around each cell for the slope, takes the
largest height jump to a neighbour for the step, and derives a cost and a blocked flag.

**Tech Stack:** C++20, Eigen (already bundled), GTest.

**Spec:** `docs/design/rover-3d-terrain.md` (section "InHouseROS: `ihrs::algo::perception`").
This plan is PR 1 of four; PRs 2–4 (demo repo) get their own plans.

## Global Constraints

- C++20, no new dependency (Eigen is already there); minimal preset keeps building.
- debug, sanitize and tsan builds green.
- Style of `ihrs::algo` perception files: camelCase methods, `member_` fields, 4-space indent
  inside the namespace, `///` doc comments, lines ≤ 100 columns.
- Defaults from the spec: `max_slope` 25° (0.4363 rad), heights in metres, cells row-major
  (`j * width + i`), cell (0,0) covers `[origin, origin + resolution)`.
- Branch `feat/elevation-map`; PR title `feat: elevation map and traversability in ihrs::algo`.

## Review Focus

- Non-finite points (NaN or inf coordinates, e.g. from a missed ray) must be ignored, not poison a
  cell. Test in Task 1.
- Non-finite values passed to `setHeights` mean "unknown", not a height. Test in Task 1.
- Cells at the grid edge have fewer neighbours: slope comes from the cells that exist, and a
  cell with fewer than 3 known cells in its footprint stays unknown. Test in Task 2.
- A bad grid (width, height ≤ 0 or resolution ≤ 0) throws `std::invalid_argument` instead of
  allocating garbage. Test in Task 1.
- A point far below the current estimate (sensor noise, a hole seen at a grazing angle) must not
  drag a known cell down. Test in Task 1.

---

### Task 1: `ElevationMap`

**Files:**
- Create: `libs/algo/include/ihrs/algo/perception/elevation_map.hpp`
- Create: `libs/algo/src/perception/elevation_map.cpp`
- Modify: `libs/algo/src/CMakeLists.txt` (add the source after `voxel_grid.cpp`)
- Test: `tests/algo/test_elevation_map.cpp` (register in `tests/CMakeLists.txt`, `ihrs_algo_tests`)
- Create: `docs/adr/0023-elevation-map-is-a-2-5d-grid.md`, row in `docs/adr/README.md`

**Interfaces:**
- Produces:
  ```cpp
  namespace ihrs::algo::perception {
  class ElevationMap {
  public:
      ElevationMap(int width, int height, double resolution, Vector2 origin = Vector2(0, 0));
      /// Points in the world frame, seen from `sensor`; range sets each point's variance.
      void addPoints(const Vector3& sensor, const std::vector<Vector3>& points);
      /// Row-major, size width*height; a non-finite value marks the cell unknown.
      void setHeights(const std::vector<double>& heights);   // throws invalid_argument on size
      bool cellOf(double x, double y, int& i, int& j) const;  // false outside
      bool isKnown(int i, int j) const;                       // false outside
      double height(int i, int j) const;                      // NaN if unknown or outside
      double variance(int i, int j) const;                    // NaN if unknown or outside
      int getWidth() const; int getHeight() const;
      double getResolution() const; const Vector2& getOrigin() const;
      const std::vector<double>& getHeights() const;          // NaN where unknown
  };
  }
  ```

- [ ] **Step 1: Write the failing tests** in `tests/algo/test_elevation_map.cpp`:
  - `ElevationMap.UnseenCellsAreUnknown`: new 10×10 map at 0.1 m: `isKnown(3,3)` false,
    `std::isnan(height(3,3))`.
  - `ElevationMap.FirstPointSetsHeight`: sensor (0,0,1), point (0.55,0.55,0.3) → `cellOf` gives
    (5,5), `height(5,5) == 0.3`, `variance(5,5) > 0`.
  - `ElevationMap.RepeatedPointsShrinkVariance`: same point 5×; variance strictly decreases each
    time and height stays 0.3 within 1e-9.
  - `ElevationMap.MeasurementsAverage`: points 0.30 and 0.32 at equal range → height in
    (0.30, 0.32), exactly 0.31 within 1e-9.
  - `ElevationMap.ClearlyHigherPointReplaces` (a rock): 5 points at 0.0, then one at 0.5 →
    `height == 0.5`.
  - `ElevationMap.ClearlyLowerPointIsIgnored`: 5 points at 0.3, then one at -0.5 →
    height stays 0.3 within 1e-9.
  - `ElevationMap.IgnoresPointsOutsideAndNonFinite`: points at (-1,0,0), (5,5,0) on a 10×10 at
    0.1 m, and (0.15,0.15,NaN), (inf,0.15,0): no cell known.
  - `ElevationMap.SetHeightsFillsAndMarksNonFiniteUnknown`: 2×2, `{0.1, NaN, 0.3, inf}` →
    known (0,0), (0,1); unknown (1,0), (1,1); wrong size throws `std::invalid_argument`.
  - `ElevationMap.RejectsBadGrid`: width 0, height -1, resolution 0 each throw
    `std::invalid_argument`.

- [ ] **Step 2: Run and see it fail to compile** (header missing):
  `cmake --build --preset debug -j 2>&1 | grep error | head -3`

- [ ] **Step 3: Implement** in `elevation_map.hpp/.cpp`. Values:
  - point variance `σ² = (0.02 + 0.01 · range)²` m², range = `|point − sensor|`;
  - fusion when known: `h' = (σ²·h + v·z)/(v + σ²)`, `v' = v·σ²/(v + σ²)` (v = cell variance);
  - gate: `z > h + 3·sqrt(v + σ²)` → `h = z, v = σ²`; `z < h − 3·sqrt(v + σ²)` → ignore.

- [ ] **Step 4: Run and see them pass:**
  `cmake --build --preset debug -j && ctest --preset debug -R ElevationMap` → 9 tests pass.

- [ ] **Step 5: Write ADR 0023** "The elevation map is a 2.5D grid with variance-weighted fusion"
  (template 0000): context (rover on hills, height map from lidar), decision (one height per
  cell, gate higher/lower points), consequences (no overhangs; cheap; same grid as the
  occupancy grid), alternatives (voxel grid `voxel_grid.hpp`, max-height per cell). Add its row.

- [ ] **Step 6: Commit** `feat: ElevationMap fuses 3D points into a height grid`.

### Task 2: `traversability()`

**Files:**
- Create: `libs/algo/include/ihrs/algo/perception/traversability.hpp`
- Create: `libs/algo/src/perception/traversability.cpp`
- Modify: `libs/algo/src/CMakeLists.txt`
- Test: `tests/algo/test_traversability.cpp` (register in `ihrs_algo_tests`)
- Modify: `docs/architecture.md` (algo section: one paragraph), `docs/roadmap.md` (Done item),
  commit `docs/design/rover-3d-terrain.md` and this plan.

**Interfaces:**
- Consumes: `ElevationMap` from Task 1.
- Produces:
  ```cpp
  namespace ihrs::algo::perception {
  struct TraversabilityParams {
      double max_slope = 0.4363;     // rad (25°)
      double max_step = 0.15;        // m
      double footprint_radius = 0.3; // m, plane fit radius
  };
  struct TraversabilityMap {
      int width{0}, height{0}; double resolution{0}; Vector2 origin{0, 0};
      std::vector<double> slope, step, cost; // NaN where unknown; cost in [0, 1]
      std::vector<std::uint8_t> blocked;     // 1 when slope > max_slope or step > max_step
      bool known(int i, int j) const;        // !isnan(cost)
  };
  TraversabilityMap traversability(const ElevationMap& map,
                                   const TraversabilityParams& params = {});
  }
  ```

- [ ] **Step 1: Write the failing tests** (grids 40×40 at 0.1 m filled with `setHeights`):
  - `Traversability.FlatPlaneHasZeroSlope`: all 0.2 → every inner cell slope < 1e-9, cost 0,
    not blocked.
  - `Traversability.RampAngleWithinOneDegree`: `z = tan(15°)·x` → centre cell slope within
    `1°` of 15°, not blocked.
  - `Traversability.SteepRampIsBlocked`: `z = tan(30°)·x` → centre cell blocked, cost 1.
  - `Traversability.StepAboveMaxBlocks`: z = 0 for i < 20, 0.2 for i ≥ 20 → cells (19,20) and
    (20,20) blocked; (5,20) not.
  - `Traversability.UnknownStaysUnknown`: all NaN except a 3×3 patch → cells outside the
    patch's footprint reach `known == false`, `blocked == 0`.
  - `Traversability.FewKnownCellsStayUnknown`: only 2 known cells → both unknown.
  - `Traversability.EdgeCellsUseExistingNeighbours`: 15° ramp → corner cell (0,0) slope within
    1° of 15°.

- [ ] **Step 2: Run and see it fail to compile.**

- [ ] **Step 3: Implement.** Slope: least-squares `z = a·x + b·y + c` over known cells whose
  centres lie within `footprint_radius` of the cell centre (Eigen `colPivHouseholderQr`),
  needing ≥ 3 cells whose fit has rank 3; `slope = atan(hypot(a, b))`. Step: largest
  `|h − h_n|` over known 8-neighbours (0 if none). Cost:
  `min(1, 0.7·slope/max_slope + 0.3·step/max_step)`, forced to 1 when blocked. Unknown cell
  (not known in the elevation map, or fit impossible): slope, step, cost NaN, blocked 0.

- [ ] **Step 4: Run** `ctest --preset debug -R "Traversability|ElevationMap"` → 16 pass.

- [ ] **Step 5: Docs:** architecture paragraph (what the two classes do, that the demo's 3D sim
  uses them), roadmap Done item.

- [ ] **Step 6: Commit** `feat: traversability from an elevation map`.

### Task 3: Verify and open the PR

- [ ] **Step 1:** debug, sanitize, tsan: build and `ctest`, all pass; `minimal` builds.
- [ ] **Step 2:** push `feat/elevation-map`, open the PR (why: step 5 of the rover plan, link the
  design doc), wait for CI 9/9, merge.
- [ ] **Step 3:** ask the user before the v0.10.0 release (bump PR, then `gh release create`).
